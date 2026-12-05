// SPDX-License-Identifier: BSD-3-Clause
// A MICA channel's DTE side: the character stream IOS would carry on the
// channel's TTY line, put on a pseudo-terminal, a TCP socket or a descriptor
// the caller already holds, and moved between the board's run slices.
//
// The board end is the channel's two character rings (Board::dte_read and
// dte_write). Before the call they are the Portware's AT console, if the
// channel was put in AT mode; once the call is up they are its data. What the
// firmware does in between - V.42 detection, LAPM, falling back to plain
// async - is its own; this class only moves bytes. What the DTE sends is held
// until the channel reports STEADY, because a byte on the console while the
// channel answers aborts the call, and is taken again only after a hangup.
#pragma once

#include "mica_board.h"

#include <cstdint>
#include <string>
#include <vector>

namespace mica {

// IOS's names for the channel states (the table after "Cisco MICA Digital
// Modem" in the IOS image), and the state a module -> host message reports:
// message type 0x01, whose parameter byte is five times the state's index
// (0x05 CALL_SETUP ... 0x19 EC_NEGOTIATING, 0x1E STEADY), or -1.
enum ChannelState { STATE_IDLE = 0, STATE_STEADY = 6, STATE_TERMINATING = 10 };
const char *channel_state_name(int state);
int channel_state(const std::vector<uint16_t> &message);

class Dte {
public:
    Dte() = default;
    Dte(const Dte &) = delete;
    Dte &operator=(const Dte &) = delete;
    ~Dte();

    // One of these, before the call. Each throws std::runtime_error.
    // A pseudo-terminal, raw, with `link` a symlink to its device.
    void open_pty(const std::string &link);
    // A TCP listener on [HOST:]PORT (HOST defaults to 127.0.0.1), one client
    // at a time. With no client, what MICA receives is discarded.
    void listen_tcp(const std::string &spec);
    // A descriptor already open: a pseudo-terminal master or a socket.
    void adopt(int fd);

    bool enabled() const { return m_kind != Kind::None; }
    const std::string &description() const { return m_description; }

    // Write CONNECT when the channel reaches STEADY and NO CARRIER when a
    // connected call ends, as a modem's result codes. Off by default: the
    // stream is then exactly the call's data.
    void set_result_codes(bool on) { m_result_codes = on; }
    // The channel reported `state` (from the module -> host queue).
    void state(int state);
    // The call is over: report it, and push out what is still buffered.
    void hangup();

    // Move what is waiting, both ways, between the endpoint and the rings.
    void service(Board &board, int channel);

    uint64_t to_line() const { return m_to_line; }
    uint64_t from_line() const { return m_from_line; }
    uint64_t discarded() const { return m_discarded; }

private:
    enum class Kind { None, Pty, Listener, Fd };

    void set_fd(int fd);
    void poll_endpoint();
    void flush_out();
    void close_client(const char *why);

    Kind m_kind = Kind::None;
    std::string m_description, m_link, m_device;
    int m_fd = -1;          // where the bytes go: master, client or adopted
    int m_listener = -1;
    int m_slave = -1;       // held open so the master never reads EIO
    bool m_result_codes = false, m_connected = false;
    std::vector<uint8_t> m_in, m_out;
    uint64_t m_to_line = 0, m_from_line = 0, m_discarded = 0;
};

}  // namespace mica
