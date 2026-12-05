// SPDX-License-Identifier: BSD-3-Clause
// The DTE endpoint; see mica_dte.h.
#include "mica_dte.h"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace mica {

namespace {

// Read from the endpoint only while this much is waiting for the ring, so a
// fast writer is held off by the kernel rather than buffered here.
constexpr size_t IN_LIMIT = 4096;
// And stop draining MICA's ring when this much is waiting for the endpoint,
// so a DTE that is not reading holds MICA off in turn.
constexpr size_t OUT_LIMIT = 65536;

const char *const STATE_NAMES[] = {
    "IDLE", "CALL_SETUP", "CONNECT", "LINK", "TRAINUP", "EC_NEGOTIATING",
    "STEADY", "SS_RETRAINING", "SS_SHIFTINGSPEED", "SS_ESCAPE", "TERMINATING",
};
constexpr int STATE_COUNT = int(sizeof(STATE_NAMES) / sizeof(STATE_NAMES[0]));
constexpr uint16_t MESSAGE_STATE = 0x01;

[[noreturn]] void fail(const std::string &what)
{
    throw std::runtime_error(what + ": " + std::strerror(errno));
}

void set_nonblocking(int fd)
{
    const int flags = fcntl(fd, F_GETFL);
    if(flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0)
        fail("cannot make the DTE descriptor non-blocking");
}

}  // namespace

const char *channel_state_name(int state)
{
    return state >= 0 && state < STATE_COUNT ? STATE_NAMES[state] : "UNKNOWN";
}

int channel_state(const std::vector<uint16_t> &message)
{
    if(message.size() < 2 || (message[1] & 0xFF) != MESSAGE_STATE)
        return -1;
    const int code = message[1] >> 8;
    return code % 5 == 0 && code / 5 < STATE_COUNT ? code / 5 : -1;
}

Dte::~Dte()
{
    if(m_fd >= 0 && m_fd != m_listener)
        close(m_fd);
    if(m_listener >= 0)
        close(m_listener);
    if(m_slave >= 0)
        close(m_slave);
    // Remove the link only if it is still ours: a later board may own it.
    if(!m_link.empty()) {
        char target[1024];
        const ssize_t n = readlink(m_link.c_str(), target, sizeof(target) - 1);
        if(n > 0 && std::string(target, size_t(n)) == m_device)
            unlink(m_link.c_str());
    }
}

void Dte::set_fd(int fd)
{
    set_nonblocking(fd);
    m_fd = fd;
}

void Dte::open_pty(const std::string &link)
{
    const int master = posix_openpt(O_RDWR | O_NOCTTY);
    if(master < 0 || grantpt(master) || unlockpt(master))
        fail("cannot open a pseudo-terminal");
    const char *name = ptsname(master);
    if(!name)
        fail("cannot name the pseudo-terminal");
    m_device = name;
    // Raw, like a serial line; a program that opens it sets its own modes.
    m_slave = open(name, O_RDWR | O_NOCTTY);
    if(m_slave < 0)
        fail("cannot open " + m_device);
    termios modes;
    if(tcgetattr(m_slave, &modes) == 0) {
        cfmakeraw(&modes);
        tcsetattr(m_slave, TCSANOW, &modes);
    }
    // Replace the link in one step, so it never dangles.
    const std::string temporary = link + ".new";
    unlink(temporary.c_str());
    if(symlink(name, temporary.c_str()) || rename(temporary.c_str(), link.c_str()))
        fail("cannot link " + link + " to " + m_device);
    m_link = link;
    set_fd(master);
    m_kind = Kind::Pty;
    m_description = link + " -> " + m_device;
}

void Dte::listen_tcp(const std::string &spec)
{
    const size_t colon = spec.rfind(':');
    const std::string host = colon == std::string::npos ? "127.0.0.1" : spec.substr(0, colon);
    const std::string port = colon == std::string::npos ? spec : spec.substr(colon + 1);
    addrinfo hints{}, *found = nullptr;
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = AI_PASSIVE;
    if(const int error = getaddrinfo(host.empty() ? nullptr : host.c_str(), port.c_str(), &hints, &found))
        throw std::runtime_error("cannot resolve " + spec + ": " + gai_strerror(error));
    int listener = -1;
    for(addrinfo *address = found; address && listener < 0; address = address->ai_next) {
        listener = socket(address->ai_family, address->ai_socktype, address->ai_protocol);
        if(listener < 0)
            continue;
        const int on = 1;
        setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
        if(bind(listener, address->ai_addr, address->ai_addrlen) || listen(listener, 1)) {
            close(listener);
            listener = -1;
        }
    }
    freeaddrinfo(found);
    if(listener < 0)
        fail("cannot listen on " + spec);
    set_nonblocking(listener);
    m_listener = listener;
    m_kind = Kind::Listener;
    m_description = "tcp " + (host.empty() ? std::string("*") : host) + ":" + port;
}

void Dte::adopt(int fd)
{
    set_fd(fd);
    m_kind = Kind::Fd;
    m_description = "fd " + std::to_string(fd);
}

void Dte::close_client(const char *why)
{
    std::fprintf(stderr, "DTE: client %s\n", why);
    close(m_fd);
    m_fd = -1;
    m_in.clear();
}

void Dte::state(int state)
{
    if(state == STATE_STEADY && !m_connected) {
        m_connected = true;
        if(m_result_codes)
            m_out.insert(m_out.end(), {'\r', '\n', 'C', 'O', 'N', 'N', 'E', 'C', 'T', '\r', '\n'});
    } else if((state == STATE_TERMINATING || state == STATE_IDLE) && m_connected) {
        hangup();
    }
}

void Dte::hangup()
{
    if(m_connected && m_result_codes) {
        static const char text[] = "\r\nNO CARRIER\r\n";
        m_out.insert(m_out.end(), text, text + sizeof(text) - 1);
    }
    m_connected = false;
    // A little patience for a reader that is keeping up.
    for(int tries = 0; tries < 50 && m_fd >= 0 && !m_out.empty(); ++tries) {
        flush_out();
        if(!m_out.empty())
            usleep(2000);
    }
}

void Dte::poll_endpoint()
{
    if(m_kind == Kind::Listener && m_fd < 0) {
        const int client = accept(m_listener, nullptr, nullptr);
        if(client < 0)
            return;
        const int on = 1;
        setsockopt(client, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
        set_fd(client);
        std::fprintf(stderr, "DTE: client connected on %s\n", m_description.c_str());
    }
    if(m_fd < 0 || m_in.size() >= IN_LIMIT)
        return;
    uint8_t buffer[IN_LIMIT];
    const ssize_t n = read(m_fd, buffer, IN_LIMIT - m_in.size());
    if(n > 0) {
        m_in.insert(m_in.end(), buffer, buffer + n);
    } else if(n == 0 || (errno != EAGAIN && errno != EINTR && errno != EIO)) {
        // EIO is a pseudo-terminal with nothing on the other side yet; the
        // held slave makes it rare. End of file is a client gone.
        if(m_kind == Kind::Pty)
            return;
        close_client(n == 0 ? "closed" : std::strerror(errno));
    }
}

void Dte::flush_out()
{
    if(m_fd < 0 || m_out.empty())
        return;
    const ssize_t n = write(m_fd, m_out.data(), m_out.size());
    if(n > 0)
        m_out.erase(m_out.begin(), m_out.begin() + n);
    else if(n < 0 && errno != EAGAIN && errno != EINTR && m_kind != Kind::Pty)
        close_client(std::strerror(errno));
}

void Dte::service(Board &board, int channel)
{
    if(!enabled())
        return;
    poll_endpoint();
    // Only while the call is up: before it the rings are the AT console,
    // where a keystroke aborts the answer ("AT mode command abort").
    if(m_connected && !m_in.empty()) {
        const size_t taken = board.dte_write(channel, m_in.data(), m_in.size());
        m_in.erase(m_in.begin(), m_in.begin() + taken);
        m_to_line += taken;
    }
    uint8_t buffer[1024];
    while(m_out.size() < OUT_LIMIT) {
        const size_t n = board.dte_read(channel, buffer, sizeof(buffer));
        if(!n)
            break;
        m_from_line += n;
        if(m_fd < 0)
            m_discarded += n;   // a listener with no client
        else
            m_out.insert(m_out.end(), buffer, buffer + n);
    }
    flush_out();
}

}  // namespace mica
