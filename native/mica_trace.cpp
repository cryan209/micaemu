// SPDX-License-Identifier: BSD-3-Clause
// Replay a recorded call into the board and look inside the C53 while it
// runs. The call is mica_line's exactly - the same boot, answer setup, two
// primed blocks and 100,000-instruction slices - with the far end replaced
// by the caller's side of a capture (mica_line's or mica_sip.py's
// --capture-peer: what MICA was fed, block for block), so a live call
// replays byte-identically.
//
//   mica_trace CALLER.g711 [--map FILE] [--seconds S] [--capture FILE]
//   mica_trace [options] -- PEER ARGS...     a live peer in place of the replay,
//                                            exchanged with as mica_line does
//              [--no-at-mode]        boot without attaching the AT terminals
//              [--prime N]           blocks of line delay, as mica_line --prime (2)
//              [--from S] [--to S]
//              [--events]            DSP writes into i960 memory, with PC and stack
//              [--pcs MS]            where the C53 runs: top PCs per MS window
//              [--watch ADDR]...     C53 data cells, printed when they change
//              [--greg VALUE]       filter data watches, PC samples and dumps by GREG
//              [--writers-range LO HI] track writes to an inclusive DSP data range
//              [--callers ADDR MS]   who calls C53 routine ADDR, per MS window
//              [--capture-pc PC FILE] record ACC/DP/carry and selected memory at PC
//              [--capture-word ADDR] memory word to include (repeatable)
//              [--host]              act as IOS for channel 0: take and clear the
//                                    module -> host queue, consume the module ->
//                                    host character ring, log both and the
//                                    channel's state handler as it changes
//              [--host-output FILE]  save every received host byte without log formatting
//              [--watch-bus ADDR]... i960 bus half-words, printed when they change
//              [--watch-writer ADDR] i960 instructions that change the bus half-word ADDR,
//                                    with the processor's priority
//              [--i960 LO HI MS]     i960 code run in LO..HI, by 64-byte block, per MS
//              [--dump-i960 S FILE]  i960 Portware region (0xFEF00000, 1 MB) at call time S
//              [--option N V]...     IOS option N (S-register N+10) = V, before call setup
//              [--option-at T N V]   send an IOS option at call time T
//              [--host-command OP P]... host queue command OP with parameter byte P,
//                                    before call setup (0x28 P: set framing mode)
//              [--at T OP P]...      the same, at call time T
//              [--send T TEXT]...    put TEXT (\r for CR) on channel 0's host -> module
//                                    character ring at call time T
//              [--profile FILE]      every C53 instruction executed between --from and
//                                    --to, counted by address: "pc count opcode" lines
//              [--writers ADDR]      which C53 instructions write data cell ADDR between
//                                    --from and --to, with counts and the first values
//              [--writes-to FILE]    with --writers, every change as "time pc value" lines
//              [--dump S PREFIX]     C53 program and data memory at call time S,
//                                    as PREFIX.prog and PREFIX.data (64K LE words)
//              [--greg N]            restrict DSP watches, PC samples and dump to
//                                    one GREG memory bank (0 or 0x80)
//
// Times are call time: seconds of MICA's audio since the answer. --from and
// --to limit what is printed; the call always runs from the start.
#include "mica_board.h"

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

namespace {

constexpr size_t BLOCK_OCTETS = 160;
constexpr int PRIME_BLOCKS = 2;
constexpr uint64_t LINK_RUN_SLICE = 100000;

std::vector<uint8_t> read_file(const std::string &path)
{
    std::ifstream file(path, std::ios::binary);
    if(!file) {
        std::fprintf(stderr, "cannot read %s\n", path.c_str());
        std::exit(2);
    }
    return {std::istreambuf_iterator<char>(file), {}};
}

}  // namespace

int main(int argc, char **argv)
{
    std::string map = "mica-portware-map.bin", caller_path, capture;
    double seconds = 0.0, from = 0.0, to = 1e9, pcs_ms = 0.0;
    bool events = false, host = false, at_mode = true;
    std::string host_output_path;
    int prime_blocks = PRIME_BLOCKS;
    char **peer_argv = nullptr;
    std::vector<uint16_t> watch;
    std::vector<uint32_t> watch_bus;
    std::vector<uint16_t> options;
    std::vector<std::pair<uint8_t, uint8_t>> host_commands;
    struct Timed { double at; uint8_t opcode, parameter; };
    std::vector<Timed> timed;
    struct TimedOption { double at; uint16_t index, value; };
    std::vector<TimedOption> timed_options;
    std::vector<std::pair<double, std::string>> sends;
    uint32_t i960_lo = 1, i960_hi = 0;
    uint32_t watch_writer = 0;
    double i960_ms = 0;
    double dump_at = -1.0, callers_ms = 0.0, dump_i960_at = -1.0;
    std::string profile_path;
    int writers_of = -1;
    int writers_last = -1;
    FILE *writes_out = nullptr;
    int capture_pc = -1;
    std::string capture_pc_path;
    std::vector<uint16_t> capture_words;
    FILE *captures_out = nullptr;
    std::map<uint16_t, std::pair<uint64_t, std::vector<uint16_t>>> writers;
    uint64_t rx_underruns = 0, frames_seen = 0, dxr_seen = 0, drr_seen = 0, dxr_base = 0, frames_base = 0;
    int64_t dxr_net_seen = 0;
    double dxr_from = 0.0, dxr_report = 0.0;
    size_t rx_min_pending = SIZE_MAX;
    double rx_second = 0.0;
    std::map<uint16_t, std::pair<uint64_t, uint16_t>> profile;
    std::string dump_i960_path;
    int callers_of = -1;
    std::string dump_prefix;
    int greg_filter = -1;
    for(int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> std::string {
            if(i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", arg.c_str()); std::exit(2); }
            return argv[++i];
        };
        if(arg == "--") { if(i + 1 < argc) peer_argv = argv + i + 1; break; }
        else if(arg == "--map") map = value();
        else if(arg == "--no-at-mode") at_mode = false;
        else if(arg == "--prime") prime_blocks = std::stoi(value());
        else if(arg == "--seconds") seconds = std::stod(value());
        else if(arg == "--capture") capture = value();
        else if(arg == "--from") from = std::stod(value());
        else if(arg == "--to") to = std::stod(value());
        else if(arg == "--events") events = true;
        else if(arg == "--host") host = true;
        else if(arg == "--host-output") { host_output_path = value(); host = true; }
        else if(arg == "--pcs") pcs_ms = std::stod(value());
        else if(arg == "--profile") profile_path = value();
        else if(arg == "--writers") writers_of = int(std::stoul(value(), nullptr, 0));
        else if(arg == "--writers-range") {
            writers_of = int(std::stoul(value(), nullptr, 0));
            writers_last = int(std::stoul(value(), nullptr, 0));
            if(writers_of < 0 || writers_last < writers_of || writers_last > 0xffff) return 2;
        }
        else if(arg == "--writes-to") writes_out = std::fopen(value().c_str(), "w");
        else if(arg == "--callers") { callers_of = int(std::stoul(value(), nullptr, 0)); callers_ms = std::stod(value()); }
        else if(arg == "--capture-pc") {
            capture_pc = int(std::stoul(value(), nullptr, 0));
            capture_pc_path = value();
            if(capture_pc < 0 || capture_pc > 0xffff) return 2;
        }
        else if(arg == "--capture-word") {
            unsigned address = unsigned(std::stoul(value(), nullptr, 0));
            if(address > 0xffff || capture_words.size() >= 255) return 2;
            capture_words.push_back(uint16_t(address));
        }
        else if(arg == "--dump-i960") { dump_i960_at = std::stod(value()); dump_i960_path = value(); }
        else if(arg == "--dump") { dump_at = std::stod(value()); dump_prefix = value(); }
        else if(arg == "--greg") {
            greg_filter = int(std::stoul(value(), nullptr, 0));
            if(greg_filter != 0 && greg_filter != 0x80) {
                std::fprintf(stderr, "--greg must be 0 or 0x80\n");
                return 2;
            }
        }
        else if(arg == "--i960") {
            i960_lo = uint32_t(std::stoul(value(), nullptr, 0));
            i960_hi = uint32_t(std::stoul(value(), nullptr, 0));
            i960_ms = std::stod(value());
        }
        else if(arg == "--option") {
            const uint16_t index = uint16_t(std::stoul(value(), nullptr, 0));
            options.push_back(uint16_t((index << 8) | 0x07));
            options.push_back(uint16_t(std::stoul(value(), nullptr, 0)));
        }
        else if(arg == "--host-command") {
            const uint8_t opcode = uint8_t(std::stoul(value(), nullptr, 0));
            host_commands.emplace_back(opcode, uint8_t(std::stoul(value(), nullptr, 0)));
        }
        else if(arg == "--option-at") {
            const double at = std::stod(value());
            const uint16_t index = uint16_t(std::stoul(value(), nullptr, 0));
            timed_options.push_back({at, index, uint16_t(std::stoul(value(), nullptr, 0))});
        }
        else if(arg == "--at") {
            const double at = std::stod(value());
            const uint8_t opcode = uint8_t(std::stoul(value(), nullptr, 0));
            timed.push_back({at, opcode, uint8_t(std::stoul(value(), nullptr, 0))});
        }
        else if(arg == "--send") {
            const double at = std::stod(value());
            std::string text;
            const std::string raw = value();
            for(const char *c = raw.c_str(); *c; ++c) {
                if(c[0] == '\\' && c[1] == 'r') { text += '\r'; ++c; }
                else if(c[0] == '\\' && c[1] == 'n') { text += '\n'; ++c; }
                else text += *c;
            }
            sends.emplace_back(at, text);
        }
        else if(arg == "--watch-writer") watch_writer = uint32_t(std::stoul(value(), nullptr, 0));
        else if(arg == "--watch-bus") watch_bus.push_back(uint32_t(std::stoul(value(), nullptr, 0)));
        else if(arg == "--watch") watch.push_back(uint16_t(std::stoul(value(), nullptr, 0)));
        else if(arg[0] != '-' && caller_path.empty()) caller_path = arg;
        else { std::fprintf(stderr, "unknown argument %s\n", arg.c_str()); return 2; }
    }
    if(caller_path.empty() && !peer_argv) {
        std::fprintf(stderr, "usage: mica_trace CALLER.g711 [options]; see the source\n");
        return 2;
    }
    const std::vector<uint8_t> caller = peer_argv ? std::vector<uint8_t>() : read_file(caller_path);
    int peer_to = -1, peer_from = -1;
    pid_t peer_pid = -1;
    if(peer_argv) {
        int in[2], out[2];
        if(pipe(in) || pipe(out) || (peer_pid = fork()) < 0) {
            std::perror("mica_trace: cannot start the peer");
            return 2;
        }
        if(peer_pid == 0) {
            dup2(in[0], 0);
            dup2(out[1], 1);
            close(in[0]); close(in[1]); close(out[0]); close(out[1]);
            execvp(peer_argv[0], peer_argv);
            _exit(127);
        }
        close(in[0]);
        close(out[1]);
        peer_to = in[1];
        peer_from = out[0];
        std::signal(SIGPIPE, SIG_IGN);
    }

    mica::Board board(read_file(map));
    board.set_at_mode_on_boot(at_mode);
    board.boot();

    courier::C5xCore &core = board.dsp(0);
    // Call time starts at the answer; until then (call setup) it reads 0.
    size_t start = SIZE_MAX;
    // Call time: MICA's transmitted audio since the answer, two lanes an octet.
    auto now = [&] { return start == SIZE_MAX ? 0.0 : (core.g711_tx().size() - start) / 16000.0; };
    auto in_window = [&](double t) { return t >= from && t <= to; };
    auto in_bank = [&] { return greg_filter < 0 || (core.register_value(0x05) & 0xFF) == greg_filter; };

    if(events)
        board.on_dsp_write = [&](int dsp, uint32_t address, uint16_t value) {
            const double t = now();
            if(!in_window(t))
                return;
            const auto state = core.state();
            std::printf("%8.3f  dsp%d  %08x <- %04x   pc %04x  stack %04x %04x %04x %04x\n", t, dsp,
                        address, value, state.pc, core.stack_entry(0), core.stack_entry(1),
                        core.stack_entry(2), core.stack_entry(3));
        };

    std::vector<uint16_t> watched(watch.size());
    for(size_t i = 0; i < watch.size(); ++i)
        watched[i] = core.data(watch[i]);
    // PC samples per window: pc -> count, and the return address under it.
    std::map<uint16_t, uint64_t> pc_counts, caller_counts;
    double window_start = -1.0;
    uint64_t window_samples = 0;
    auto flush_window = [&] {
        if(window_samples == 0)
            return;
        std::vector<std::pair<uint64_t, uint16_t>> top, callers;
        for(auto &[pc, n] : pc_counts) top.push_back({n, pc});
        for(auto &[pc, n] : caller_counts) callers.push_back({n, pc});
        std::sort(top.rbegin(), top.rend());
        std::sort(callers.rbegin(), callers.rend());
        std::printf("%8.3f  pcs", window_start);
        for(size_t i = 0; i < std::min<size_t>(top.size(), 8); ++i)
            std::printf(" %04x:%.0f%%", top[i].second, 100.0 * top[i].first / window_samples);
        std::printf("   |  under");
        for(size_t i = 0; i < std::min<size_t>(callers.size(), 4); ++i)
            std::printf(" %04x:%.0f%%", callers[i].second, 100.0 * callers[i].first / window_samples);
        std::printf("\n");
        pc_counts.clear();
        caller_counts.clear();
        window_samples = 0;
    };
    auto dump = [&] {
        std::vector<uint16_t> program(65536), data(65536);
        for(unsigned a = 0; a < 65536; ++a) {
            program[a] = core.program(uint16_t(a));
            data[a] = core.data(uint16_t(a));
        }
        std::ofstream(dump_prefix + ".prog", std::ios::binary)
            .write(reinterpret_cast<const char *>(program.data()), 131072);
        std::ofstream(dump_prefix + ".data", std::ios::binary)
            .write(reinterpret_cast<const char *>(data.data()), 131072);
        std::fprintf(stderr, "dumped C53 memory at %.3f s, pc %04x; timer TIM %04x PRD %04x TCR %04x; IMR %04x GREG %02x\n",
                     now(), core.state().pc, core.register_value(0x24), core.register_value(0x25),
                     core.register_value(0x26), core.register_value(0x04), core.register_value(0x05) & 0xFF);
        const auto clock = core.codec_state();
        std::fprintf(stderr, "PCM clock: cycles %llu next %llu period %u irq %d\n",
                     (unsigned long long)clock.cycles, (unsigned long long)clock.line_frame_next_cycle,
                     clock.frame_period, clock.line_frame_irq);
    };
    std::map<uint16_t, uint64_t> calls;
    double calls_start = -1.0;
    auto flush_calls = [&] {
        if(calls.empty())
            return;
        std::printf("%8.3f  calls to %04x from", calls_start, callers_of);
        for(auto &[from, n] : calls)
            std::printf(" %04x:%llu", from, (unsigned long long)n);
        std::printf("\n");
        calls.clear();
    };
    if(writers_of >= 0) {
        core.set_data_trace(true);
        core.set_data_trace_range(uint16_t(writers_of), uint16_t(writers_last < 0 ? writers_of : writers_last), true);
        core.set_data_trace_changes_only(false);
    }
    if(callers_of >= 0)
        core.set_pc_trace_range(uint16_t(callers_of), uint16_t(callers_of));
    else if(!profile_path.empty())
        core.set_pc_trace_range(0x0000, 0xFFFF);
    if(capture_pc >= 0) {
        // Capture GREG at execution time, rather than when the queue is drained.
        std::vector<uint16_t> addresses = {0x05};
        addresses.insert(addresses.end(), capture_words.begin(), capture_words.end());
        core.set_pc_capture(uint16_t(capture_pc), addresses);
        captures_out = std::fopen(capture_pc_path.c_str(), "w");
        if(!captures_out) { std::perror(capture_pc_path.c_str()); return 2; }
        std::fprintf(captures_out, "time instructions cycles acc dp carry greg");
        for(uint16_t address : capture_words) std::fprintf(captures_out, " %04x", address);
        std::fprintf(captures_out, "\n");
    }
    // The channel's host side (tools/mica_host.py, mica_at.py): a character
    // ring and a message queue each way, 0x800 apart per channel.
    uint32_t handler = 0;
    uint64_t ring_bytes = 0;
    FILE *host_output = nullptr;
    if(!host_output_path.empty()) {
        host_output = std::fopen(host_output_path.c_str(), "wb");
        if(!host_output) { std::perror(host_output_path.c_str()); return 2; }
    }
    auto serve_host = [&](double t) {
        const uint32_t now_handler = board.channel_handler(0);
        if(now_handler != handler) {
            if(in_window(t))
                std::printf("%8.3f  handler %08x -> %08x\n", t, handler, now_handler);
            handler = now_handler;
        }
        std::vector<uint16_t> message;
        while(board.take_message(0, message)) {
            if(in_window(t)) {
                std::printf("%8.3f  to IOS [%04x]", t, message[0]);
                for(size_t i = 1; i < message.size(); ++i)
                    std::printf(" %04x", message[i]);
                std::printf("\n");
            }
        }
        uint8_t out[1024];
        while(const size_t n = board.dte_read(0, out, sizeof(out))) {
            std::string text, hex;
            for(size_t i = 0; i < n; ++i) {
                const uint8_t c = out[i];
                text += (c >= 0x20 && c < 0x7F) ? char(c) : '.';
                char h[4];
                std::snprintf(h, sizeof h, "%02x ", c);
                hex += h;
            }
            ring_bytes += n;
            if(host_output && std::fwrite(out, 1, n, host_output) != n) {
                std::perror(host_output_path.c_str()); std::exit(2);
            }
            if(in_window(t))
                std::printf("%8.3f  ring out: %s  |%s|\n", t, hex.c_str(), text.c_str());
        }
    };
    std::vector<uint32_t> bus_seen(watch_bus.size(), 0x10000);
    std::map<uint32_t, uint64_t> i960_blocks;
    double i960_start = -1;
    auto flush_i960 = [&] {
        if(i960_blocks.empty())
            return;
        std::printf("%8.3f  i960", i960_start);
        for(auto &[block, n] : i960_blocks)
            std::printf(" %06x:%llu", block & 0xFFFFFF, (unsigned long long)n);
        std::printf("\n");
        i960_blocks.clear();
    };
    // --watch-writer: a C53 buffer in i960 memory, header first (write index,
    // read index), watched from both sides - the i960 instruction behind
    // each change to the word, and the C53's host-port reads of the buffer
    // and its writes to the read index.
    uint32_t writer_value = 0, writer_ip = 0;
    if(watch_writer) {
        board.on_dsp_read = [&](int, uint32_t address, unsigned count) {
            const double t = now();
            if(in_window(t) && address <= watch_writer + 0x80 && address + count * 2 > watch_writer)
                std::printf("%8.3f  dsp reads %08x x%u  (+0 %04x +2 %04x)  dsp cycle %llu\n", t, address, count,
                            board.bus_read(watch_writer, 2), board.bus_read(watch_writer + 2, 2),
                            (unsigned long long)core.state().cycles);
        };
        board.on_dsp_write = [&, previous = board.on_dsp_write](int dsp, uint32_t address, uint16_t value) {
            if(previous) previous(dsp, address, value);
            const double t = now();
            if(in_window(t) && address == watch_writer + 2)
                std::printf("%8.3f  dsp writes +2 = %04x  dsp cycle %llu\n", t, value, (unsigned long long)core.state().cycles);
        };
        board.cpu().on_instruction = [&](uint32_t ip, uint32_t) {
            const uint32_t v = board.bus_read(watch_writer, 2);
            if(v != writer_value) {
                const double t = now();
                if(in_window(t))
                    std::printf("%8.3f  i960 %08x: %04x -> %04x  by %08x  pri %u\n", t, watch_writer, writer_value, v,
                                writer_ip, (board.cpu().pc() >> 16) & 0x1F);
                writer_value = v;
            }
            writer_ip = ip;
            return true;
        };
    }
    else if(i960_hi >= i960_lo)
        board.cpu().on_instruction = [&](uint32_t ip, uint32_t) {
            if(ip >= i960_lo && ip <= i960_hi) {
                const double t = now();
                if(in_window(t)) {
                    if(i960_start < 0 || t >= i960_start + i960_ms / 1000.0) {
                        flush_i960();
                        i960_start = t;
                    }
                    ++i960_blocks[ip & ~0x3Fu];
                }
            }
            return true;
        };
    board.on_slice = [&] {
        const double t = now();
        if(host)
            serve_host(t);
        // What does not fit in the ring goes in later slices.
        for(auto &[at, text] : sends)
            if(at >= 0 && start != SIZE_MAX && t >= at && !text.empty()) {
                const size_t n = board.dte_write(0, reinterpret_cast<const uint8_t *>(text.data()), text.size());
                if(n)
                    std::printf("%8.3f  ring in: %zu bytes\n", t, n);
                text.erase(0, n);
            }
        for(Timed &command : timed)
            if(command.at >= 0 && start != SIZE_MAX && t >= command.at &&
               board.host_command(0, command.opcode, command.parameter)) {
                std::printf("%8.3f  host command %02x %02x\n", t, command.opcode, command.parameter);
                command.at = -1;
            }
        for(auto &option : timed_options)
            if(option.at >= 0 && start != SIZE_MAX && t >= option.at &&
               board.send(0, {uint16_t((option.index << 8) | 7), option.value}, 1)) {
                std::printf("%8.3f  host option %u = %u\n", t, option.index, option.value);
                option.at = -1;
            }
        for(size_t i = 0; i < watch_bus.size(); ++i) {
            const uint32_t v = board.bus_read(watch_bus[i], 2);
            if(v != bus_seen[i] && in_window(t))
                std::printf("%8.3f  bus %08x: %04x -> %04x\n", t, watch_bus[i], bus_seen[i] & 0xFFFF, v);
            bus_seen[i] = v;
        }
        if(callers_of >= 0) {
            if(in_window(t)) {
                if(calls_start < 0 || t >= calls_start + callers_ms / 1000.0) {
                    flush_calls();
                    calls_start = t;
                }
                for(uint64_t entry : core.pc_trace())
                    ++calls[uint16_t(entry >> 16)];
            }
            core.clear_pc_trace();
        }
        {
            // One serial frame carries one DXR word out and one DRR word in.
            // A frame the C53 did not write DXR for re-sends the stale word; one
            // it did not read DRR for loses a received sample.
            const auto serial = core.serial_state();
            const uint64_t frames = core.g711_tx().size() / 2;
            // Net over the call: a slice boundary can fall between a frame and
            // its write, so only a running total that walks away means anything.
            if(frames_seen && in_window(t)) {
                const int64_t net = int64_t(serial.dxr_writes - dxr_base) - int64_t(frames - frames_base);
                if(net != dxr_net_seen && (net > dxr_net_seen + 1 || net < dxr_net_seen - 1 || t >= dxr_report + 1.0)) {
                    std::printf("%8.3f  serial: DXR writes minus frames sent since %.1f s: %+lld\n", t, dxr_from, (long long)net);
                    dxr_net_seen = net;
                    dxr_report = t;
                }
            } else if(!frames_seen || !in_window(t)) {
                dxr_base = serial.dxr_writes; frames_base = frames; dxr_from = t; dxr_net_seen = 0; dxr_report = t;
            }
            frames_seen = frames; dxr_seen = serial.dxr_writes; drr_seen = serial.drr_reads;
        }
        {
            // A C53 serial read that finds the receive queue empty gets an
            // idle octet: a slip of the whole received stream.
            const uint64_t under = core.g711_rx_underruns();
            if(under != rx_underruns && in_window(t))
                std::printf("%8.3f  receive queue underrun (%llu total), %zu octets pending\n", t,
                            (unsigned long long)under, core.g711_rx_pending());
            rx_underruns = under;
            rx_min_pending = std::min(rx_min_pending, core.g711_rx_pending());
            if(t >= rx_second + 1.0) {
                if(in_window(t))
                    std::printf("%8.3f  receive queue: least %zu octets pending over the last second\n", t, rx_min_pending);
                rx_second = t;
                rx_min_pending = SIZE_MAX;
            }
        }
        if(writers_of >= 0) {
            if(in_window(t))
                for(const auto &event : core.data_events())
                    if(event.address >= writers_of && event.address <= (writers_last < 0 ? writers_of : writers_last)) {
                        auto &cell = writers[event.pc];
                        ++cell.first;
                        if(cell.second.size() < 12) cell.second.push_back(event.value);
                        if(writes_out) {
                            std::fprintf(writes_out, "%.6f %04x %04x", t, event.pc, event.value);
                            if(writers_last >= 0) std::fprintf(writes_out, " %04x", event.address);
                            std::fprintf(writes_out, "\n");
                        }
                    }
            core.clear_data_events();
        }
        if(!profile_path.empty() && callers_of < 0) {
            if(in_window(t))
                for(uint64_t entry : core.pc_trace()) {
                    auto &cell = profile[uint16_t(entry >> 48)];
                    ++cell.first;
                    cell.second = uint16_t(entry >> 32);
                }
            core.clear_pc_trace();
        }
        if(captures_out) {
            if(in_window(t))
                for(const auto &row : core.pc_captures()) {
                    if(greg_filter >= 0 && (row[5] & 0xff) != unsigned(greg_filter)) continue;
                    std::fprintf(captures_out, "%.6f %llu %llu %08x %04x %llu %02x", t,
                        (unsigned long long)row[0], (unsigned long long)row[1],
                        unsigned(row[2]), unsigned(row[3]), (unsigned long long)row[4], unsigned(row[5]));
                    for(size_t i = 6; i < row.size(); ++i) std::fprintf(captures_out, " %04x", unsigned(row[i]));
                    std::fprintf(captures_out, "\n");
                }
            core.clear_pc_captures();
        }
        if(dump_i960_at >= 0 && t >= dump_i960_at) {
            std::vector<uint8_t> ram(0x100000);
            for(uint32_t a = 0; a < ram.size(); ++a)
                ram[a] = uint8_t(board.bus_read(0xFEF00000 + a, 1));
            std::ofstream(dump_i960_path, std::ios::binary)
                .write(reinterpret_cast<const char *>(ram.data()), std::streamsize(ram.size()));
            std::fprintf(stderr, "dumped the i960 Portware region at %.3f s\n", t);
            dump_i960_at = -1.0;
        }
        if(dump_at >= 0 && t >= dump_at && in_bank()) {
            dump();
            dump_at = -1.0;
        }
        for(size_t i = 0; i < watch.size(); ++i) {
            if(!in_bank())
                continue;
            const uint16_t v = watch[i] < 0x60 ? core.register_value(watch[i]) : core.data(watch[i]);
            if(v != watched[i] && in_window(t))
                std::printf("%8.3f  data %04x: %04x -> %04x   pc %04x\n", t, watch[i], watched[i], v,
                            core.state().pc);
            watched[i] = v;
        }
        if(pcs_ms > 0 && in_window(t) && in_bank()) {
            if(window_start < 0 || t >= window_start + pcs_ms / 1000.0) {
                flush_window();
                window_start = t;
            }
            ++pc_counts[core.state().pc & 0xFFF0];
            ++caller_counts[core.stack_entry(0)];
            ++window_samples;
        }
    };

    // Call setup, traced: the hooks are all in place by now.
    if(!options.empty()) {
        if(!board.send(0, options, uint16_t(options.size() / 2)))
            std::fprintf(stderr, "mica_trace: the host queue is busy; options not sent\n");
        board.run(300000);
    }
    for(auto [opcode, parameter] : host_commands) {
        if(!board.host_command(0, opcode, parameter))
            std::fprintf(stderr, "mica_trace: the host queue is busy; command %#x not sent\n", opcode);
        board.run(300000);
    }
    board.configure_call(0, false);
    board.run(300000);
    board.dsp_command(0, 0xA0, {0});
    start = core.g711_tx().size();
    const uint64_t call_drr_base = core.serial_state().drr_reads;
    size_t cursor = start, offset = 0;
    std::vector<uint8_t> peer_rx;
    // The far end's next block, given MICA's: the capture's next, or the
    // live peer's answer to it.
    auto next_caller_block = [&](const uint8_t *mica_block) -> bool {
        uint8_t block[BLOCK_OCTETS];
        if(peer_argv) {
            auto full = [](int fd, uint8_t *b, size_t n, bool writing) {
                for(size_t done = 0; done < n;) {
                    const ssize_t k = writing ? write(fd, b + done, n - done) : read(fd, b + done, n - done);
                    if(k <= 0 && errno != EINTR) return false;
                    if(k > 0) done += size_t(k);
                }
                return true;
            };
            if(!full(peer_to, const_cast<uint8_t *>(mica_block), BLOCK_OCTETS, true) ||
               !full(peer_from, block, BLOCK_OCTETS, false))
                return false;
        } else {
            if(offset + BLOCK_OCTETS > caller.size())
                return false;
            std::copy(caller.begin() + offset, caller.begin() + offset + BLOCK_OCTETS, block);
            offset += BLOCK_OCTETS;
        }
        uint8_t packed[BLOCK_OCTETS * 2];
        for(size_t i = 0; i < BLOCK_OCTETS; ++i)
            packed[i * 2] = packed[i * 2 + 1] = block[i];
        core.queue_g711_rx(packed, sizeof(packed));
        return true;
    };
    // The primed blocks, as in mica_line: idle out, the far end's first two back.
    const std::vector<uint8_t> idle(BLOCK_OCTETS, 0xFF);
    for(int i = 0; i < prime_blocks; ++i)
        next_caller_block(idle.data());
    const double limit = seconds > 0 ? seconds : peer_argv ? 1e9 : caller.size() / 8000.0;
    bool more = true;
    while(more && now() < limit) {
        board.run(LINK_RUN_SLICE);
        const std::vector<uint8_t> &tx = core.g711_tx();
        for(size_t i = cursor; i < tx.size(); i += 2)
            peer_rx.push_back(tx[i]);
        cursor = tx.size();
        while(peer_rx.size() >= BLOCK_OCTETS) {
            more = next_caller_block(peer_rx.data());
            peer_rx.erase(peer_rx.begin(), peer_rx.begin() + BLOCK_OCTETS);
            if(!more)
                break;
        }
    }
    flush_window();
    if(captures_out) std::fclose(captures_out);
    flush_calls();
    flush_i960();
    std::fprintf(stderr, "receive serial reads: %llu for %llu PCM frames\n",
                 (unsigned long long)(core.serial_state().drr_reads - call_drr_base),
                 (unsigned long long)((core.g711_tx().size() - start) / 2));
    if(!capture.empty()) {
        const std::vector<uint8_t> &tx = core.g711_tx();
        std::ofstream(capture, std::ios::binary)
            .write(reinterpret_cast<const char *>(tx.data() + start), std::streamsize(tx.size() - start));
    }
    if(peer_pid > 0) {
        close(peer_to);
        int status = 0;
        waitpid(peer_pid, &status, 0);
        close(peer_from);
    }
    if(writes_out) std::fclose(writes_out);
    if(host_output) std::fclose(host_output);
    for(auto &[pc, cell] : writers) {
        std::printf("writer %04x: %llu changes, first values", pc, (unsigned long long)cell.first);
        for(uint16_t v : cell.second) std::printf(" %04x", v);
        std::printf("\n");
    }
    if(!profile_path.empty()) {
        FILE *out = std::fopen(profile_path.c_str(), "w");
        for(auto &[pc, cell] : profile)
            std::fprintf(out, "%04x %llu %04x\n", pc, (unsigned long long)cell.first, cell.second);
        std::fclose(out);
    }
    std::fprintf(stderr, "%llu ticks, %llu watchdogs\n", (unsigned long long)board.ticks(), (unsigned long long)board.watchdogs());
    std::fprintf(stderr, "replayed %.2f s; final handler %#010x; %llu ring bytes to IOS\n", now(),
                 board.channel_handler(0), (unsigned long long)ring_bytes);
    return 0;
}
