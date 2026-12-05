// SPDX-License-Identifier: BSD-3-Clause
// MICA on a line: boot the board, answer on channel 0, and exchange G.711
// with a far end in 160-octet (20 ms) PCMU blocks.
//
// The far end speaks the protocol of tools/v90_engine_peer.c: it reads one
// block of MICA's audio and answers with one block of its own. It is either
// a command given after `--`, spawned with pipes on its stdin and stdout, or
// - with no command - this process's own stdin and stdout, which is where a
// SIP/RTP gateway attaches (tools/mica_sip.py). In that case everything this
// program reports goes to stderr.
//
// The call lasts --seconds of MICA's audio, or with --seconds 0 until the far
// end closes its side of the protocol: the gateway's hangup.
//
// The call follows tools/mica_peer_probe.py exactly: the same boot, the same
// answer setup (options 0x23/0x24/0x01 and 0x2A with originate clear, then
// DSP command 0xA0), two primed idle blocks of line delay, and a block handed
// over only between 100,000-instruction run slices. So a deterministic peer
// gives a capture byte-identical to the probe's.
//
// --realtime paces the board to the wall clock, never letting it get more
// than --lead-ms of audio ahead, and reports how late each of MICA's 20 ms
// blocks was against its media deadline. That is the number a live line
// cares about: a block later than the gateway's jitter buffer is an underrun.
//
// Between run slices this program is IOS for channel 0: it takes the
// module's messages off the host queue, reporting the channel's state
// changes, and with --dte-pty, --dte-tcp or --dte-fd it carries the
// channel's character stream - the call's data once it is up - to a serial
// device, a socket or a descriptor it was handed (see mica_dte.h).
// --no-interrupts is the Python harness's board: no timer interrupts and no
// host queue service, so no data moves, and the capture matches the probe's.
#include "mica_board.h"
#include "mica_dte.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

namespace {

constexpr size_t BLOCK_OCTETS = 160;
constexpr int PRIME_BLOCKS = 2;     // the probe's; --prime changes it
constexpr uint64_t LINK_RUN_SLICE = 100000;
constexpr uint64_t CALL_SETUP_INSTRUCTIONS = 300000;
constexpr uint16_t DSP_ANSWER_START = 0xA0;

using Clock = std::chrono::steady_clock;

double seconds_since(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

bool read_full(int fd, uint8_t *buffer, size_t size)
{
    size_t got = 0;
    while(got < size) {
        const ssize_t n = read(fd, buffer + got, size - got);
        if(n > 0) got += size_t(n);
        else if(n < 0 && errno == EINTR) continue;
        else return false;
    }
    return true;
}

bool write_full(int fd, const uint8_t *buffer, size_t size)
{
    size_t put = 0;
    while(put < size) {
        const ssize_t n = write(fd, buffer + put, size - put);
        if(n > 0) put += size_t(n);
        else if(n < 0 && errno == EINTR) continue;
        else return false;
    }
    return true;
}

struct FarEnd {
    int to = -1, from = -1;
    pid_t pid = -1;

    // Set once the far end stops exchanging: it has hung up.
    bool gone = false;

    // One block of MICA's audio out, one block of the far end's back; false,
    // with `gone` set, when the far end has closed its side.
    bool exchange(const uint8_t *block, std::vector<uint8_t> &reply)
    {
        reply.resize(BLOCK_OCTETS);
        gone = gone || !write_full(to, block, BLOCK_OCTETS) || !read_full(from, reply.data(), BLOCK_OCTETS);
        return !gone;
    }
};

FarEnd spawn(char **argv)
{
    int in[2], out[2];
    if(pipe(in) || pipe(out))
        throw std::runtime_error("cannot create the far end's pipes");
    const pid_t pid = fork();
    if(pid < 0)
        throw std::runtime_error("cannot fork the far end");
    if(pid == 0) {
        dup2(in[0], 0);
        dup2(out[1], 1);
        close(in[0]); close(in[1]); close(out[0]); close(out[1]);
        execvp(argv[0], argv);
        std::fprintf(stderr, "cannot run %s: %s\n", argv[0], std::strerror(errno));
        _exit(127);
    }
    close(in[0]);
    close(out[1]);
    return {in[1], out[0], pid};
}

void write_file(const std::string &path, const std::vector<uint8_t> &bytes)
{
    std::ofstream file(path, std::ios::binary);
    file.write(reinterpret_cast<const char *>(bytes.data()), std::streamsize(bytes.size()));
}

void usage(const char *program)
{
    std::fprintf(stderr,
        "usage: %s [--map FILE] [--seconds S, 0 = until hangup] [--capture FILE] [--capture-peer FILE]\n"
        "          [--realtime [--lead-ms MS]] [--no-idle-skip] [--prime BLOCKS]\n"
        "          [--dte-pty LINK | --dte-tcp [HOST:]PORT | --dte-fd N] [--dte-result-codes]\n"
        "          [--no-interrupts] [-- PEER ARGS...]\n", program);
}

}  // namespace

int main(int argc, char **argv)
{
    std::string map = "mica-portware-map.bin", capture, capture_peer;
    double seconds = 12.0, lead_ms = 40.0;
    bool realtime = false, idle_skip = true, interrupts = true, result_codes = false;
    int prime_blocks = PRIME_BLOCKS, dte_fd = -1;
    std::string dte_pty, dte_tcp;
    char **peer_argv = nullptr;
    for(int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> std::string {
            if(i + 1 >= argc) { usage(argv[0]); std::exit(2); }
            return argv[++i];
        };
        if(arg == "--") { if(i + 1 < argc) peer_argv = argv + i + 1; break; }
        else if(arg == "--map") map = value();
        else if(arg == "--seconds") seconds = std::stod(value());
        else if(arg == "--capture") capture = value();
        else if(arg == "--capture-peer") capture_peer = value();
        else if(arg == "--realtime") realtime = true;
        else if(arg == "--lead-ms") lead_ms = std::stod(value());
        else if(arg == "--no-idle-skip") idle_skip = false;
        else if(arg == "--prime") prime_blocks = std::stoi(value());
        else if(arg == "--dte-pty") dte_pty = value();
        else if(arg == "--dte-tcp") dte_tcp = value();
        else if(arg == "--dte-fd") dte_fd = std::stoi(value());
        else if(arg == "--dte-result-codes") result_codes = true;
        else if(arg == "--no-interrupts") interrupts = false;
        else { usage(argv[0]); return 2; }
    }
    // With no peer command the protocol owns stdout, so reports go to stderr.
    FILE *report = peer_argv ? stdout : stderr;
    std::signal(SIGPIPE, SIG_IGN);

    std::ifstream image_file(map, std::ios::binary);
    if(!image_file) {
        std::fprintf(stderr, "cannot read %s\n", map.c_str());
        return 2;
    }
    std::vector<uint8_t> image((std::istreambuf_iterator<char>(image_file)), {});

    if(int(!dte_pty.empty()) + int(!dte_tcp.empty()) + int(dte_fd >= 0) > 1) {
        std::fprintf(stderr, "mica_line: one DTE at a time\n");
        return 2;
    }

    try {
        // The DTE first, so a link or port in use fails before the boot.
        mica::Dte dte;
        if(!dte_pty.empty()) dte.open_pty(dte_pty);
        else if(!dte_tcp.empty()) dte.listen_tcp(dte_tcp);
        else if(dte_fd >= 0) dte.adopt(dte_fd);
        dte.set_result_codes(result_codes);
        if(dte.enabled())
            std::fprintf(stderr, "DTE: %s\n", dte.description().c_str());
        if(dte.enabled() && !interrupts)
            throw std::runtime_error("--no-interrupts moves no data; it cannot have a DTE");

        const auto boot_start = Clock::now();
        mica::Board board(std::move(image));
        board.set_idle_skip(idle_skip);
        board.set_interrupts(interrupts);
        board.boot();
        courier::C5xCore &core = board.dsp(0);

        // IOS takes each message off the module's host queue as it comes,
        // from boot on: left there through call setup, the queue backs up
        // and MICA puts some 700 bytes of noise on the character ring when
        // the call reaches STEADY. The state changes are what the DTE and
        // the log want; the rest is dropped. Every slice, so the module never
        // waits on it.
        size_t answered_at = SIZE_MAX;
        auto call_time = [&] {
            return answered_at == SIZE_MAX ? 0.0 : (core.g711_tx().size() - answered_at) / 16000.0;
        };
        std::vector<uint16_t> message;
        int state = -1;
        if(interrupts)
            board.on_slice = [&] {
                while(board.take_message(0, message)) {
                    const int now = mica::channel_state(message);
                    if(now >= 0 && now != state) {
                        std::fprintf(stderr, "channel 0: %s at %.2f s\n", mica::channel_state_name(now), call_time());
                        state = now;
                        dte.state(now);
                    }
                }
            };

        if(!board.configure_call(0, false))
            throw std::runtime_error("channel 0 host queue is occupied");
        board.run(CALL_SETUP_INSTRUCTIONS);
        if(!board.dsp_command(0, DSP_ANSWER_START, {0}))
            throw std::runtime_error("channel 0 host queue is occupied");
        std::fprintf(stderr, "boot and call setup: %.2f s\n", seconds_since(boot_start));

        size_t cursor = core.g711_tx().size();
        answered_at = cursor;
        std::vector<uint8_t> captured, peer_tx, peer_rx;
        const bool until_hangup = seconds <= 0.0;
        const size_t target_samples = until_hangup ? SIZE_MAX : size_t(seconds * 8000);
        // The whole call's worth, so the buffers never reallocate mid-call;
        // an open-ended call reserves ten minutes.
        const size_t reserve = until_hangup ? 600 * 8000 : target_samples;
        captured.reserve(reserve * 2 + 0x4000);
        peer_tx.reserve(reserve + 0x4000);
        peer_rx.reserve(0x4000);

        FarEnd far = peer_argv ? spawn(peer_argv) : FarEnd{1, 0, -1};
        // One C53 carries two channels in alternating serial octets; channel
        // 0 is the even lane. The RX lane mapping is not proven, so the far
        // end goes to both.
        auto queue_caller = [&](const std::vector<uint8_t> &caller) {
            peer_tx.insert(peer_tx.end(), caller.begin(), caller.end());
            uint8_t packed[BLOCK_OCTETS * 2];
            for(size_t i = 0; i < BLOCK_OCTETS; ++i)
                packed[i * 2] = packed[i * 2 + 1] = caller[i];
            core.queue_g711_rx(packed, sizeof(packed));
        };

        const auto call_start = Clock::now();
        // Blocks of idle prime the caller - two by default, as the probe
        // does: a fixed line delay, so MICA's receive queue never runs dry
        // between slices. A gateway can ask for fewer (--prime), for less
        // round-trip delay.
        const std::vector<uint8_t> idle(BLOCK_OCTETS, 0xFF);
        std::vector<uint8_t> reply;
        for(int i = 0; i < prime_blocks && far.exchange(idle.data(), reply); ++i)
            queue_caller(reply);

        // Lateness of each of MICA's blocks against its media deadline, in ms.
        std::vector<double> lateness;
        size_t blocks = 0;
        while(!far.gone && captured.size() / 2 < target_samples) {
            if(realtime) {
                // Media time emitted so far, against wall time: never run
                // more than the lead ahead of the clock.
                const double ahead = captured.size() / 16.0 - seconds_since(call_start) * 1000.0;
                if(ahead > lead_ms)
                    std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(ahead - lead_ms));
            }
            board.run(LINK_RUN_SLICE);
            // The character stream, between run slices.
            dte.service(board, 0);
            const std::vector<uint8_t> &tx = core.g711_tx();
            const size_t first = captured.size();
            captured.insert(captured.end(), tx.begin() + cursor, tx.end());
            cursor = tx.size();
            for(size_t i = first; i < captured.size(); i += 2)
                peer_rx.push_back(captured[i]);
            size_t consumed = 0;
            while(peer_rx.size() - consumed >= BLOCK_OCTETS) {
                ++blocks;
                lateness.push_back(seconds_since(call_start) * 1000.0 - blocks * 20.0);
                if(!far.exchange(peer_rx.data() + consumed, reply))
                    break;
                consumed += BLOCK_OCTETS;
                queue_caller(reply);
            }
            peer_rx.erase(peer_rx.begin(), peer_rx.begin() + consumed);
        }
        const double call_wall = seconds_since(call_start);
        dte.hangup();
        // A fixed-length call that the far end cut short is a failure; an
        // open-ended one always ends that way.
        const bool cut_short = far.gone && !until_hangup;
        if(far.gone)
            std::fprintf(stderr, "the far end hung up after %.2f s of audio\n", captured.size() / 16000.0);

        int peer_status = 0;
        if(far.pid > 0) {
            close(far.to);
            int status = 0;
            waitpid(far.pid, &status, 0);
            close(far.from);
            peer_status = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
        }

        if(!capture.empty()) write_file(capture, captured);
        if(!capture_peer.empty()) write_file(capture_peer, peer_tx);

        size_t active = 0;
        std::set<uint8_t> distinct;
        for(size_t i = 0; i < captured.size(); i += 2) {
            active += captured[i] != 0xFF;
            distinct.insert(captured[i]);
        }
        std::fprintf(report, "G.711 octets: %zu\n", captured.size());
        std::fprintf(report, "non-idle octets: %zu\n", active);
        std::fprintf(report, "distinct codewords: %zu\n", distinct.size());
        std::fprintf(report, "final handler: %#010x\n", board.channel_handler(0));
        if(interrupts)
            std::fprintf(report, "final state: %s\n", mica::channel_state_name(state));
        if(dte.enabled())
            std::fprintf(report, "DTE: %llu bytes to the line, %llu from it, %llu of those discarded\n",
                         (unsigned long long)dte.to_line(), (unsigned long long)dte.from_line(),
                         (unsigned long long)dte.discarded());
        if(far.pid > 0)
            std::fprintf(report, "peer exit status: %d\n", peer_status);

        const double media = captured.size() / 16000.0;
        std::fprintf(report, "call: %.2f s of audio in %.2f s, %.2fx real time\n",
                     media, call_wall, media / call_wall);
        std::fprintf(report, "i960: %llu instructions, %llu of them idle passes skipped\n",
                     (unsigned long long)board.cpu().instructions(), (unsigned long long)board.idle_skipped());
        if(realtime && !lateness.empty()) {
            std::vector<double> sorted = lateness;
            std::sort(sorted.begin(), sorted.end());
            auto percentile = [&](double p) {
                return sorted[std::min(sorted.size() - 1, size_t(p * sorted.size()))];
            };
            size_t late = 0, late_block = 0;
            for(double ms : lateness) {
                late += ms > 0.0;
                late_block += ms > 20.0;
            }
            std::fprintf(report,
                "block lateness (ms, + is late): median %.2f  p99 %.2f  p99.9 %.2f  max %.2f\n",
                percentile(0.5), percentile(0.99), percentile(0.999), sorted.back());
            const size_t worst = size_t(std::max_element(lateness.begin(), lateness.end()) - lateness.begin());
            std::fprintf(report, "blocks: %zu, late %zu, more than one block late %zu; worst at %.2f s\n",
                         lateness.size(), late, late_block, (worst + 1) * 0.02);
        }
        const bool long_answer = active >= 8000;
        return long_answer && distinct.size() > 2 && peer_status == 0 && !cut_short ? 0 : 1;
    } catch(const std::exception &error) {
        std::fprintf(stderr, "mica_line: %s\n", error.what());
        return 1;
    }
}
