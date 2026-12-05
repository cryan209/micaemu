// SPDX-License-Identifier: BSD-3-Clause
// The MICA-6MOD board in C++: the i960 and its C53s, joined through the Cisco
// ASIC, with the IOS side of the channel queues.
//
// This is a port of the Python board model - tools/mica_asic.py,
// mica_i960_jx.py, mica_hostport.py, mica_host.py and the run loop in
// mica_link.py and mica_at.py - and those files remain the record of how each
// register and queue was established. The port exists for speed: in Python
// every i960 device access and every C53 host-port word is a callback out of
// native code, and a live line needs the board to keep up with 8 kHz.
//
// It is a faithful port, not a redesign. The interleave, the timer link and
// the order of every bus access are the Python harness's, so a call run here
// is byte-identical to the same call run there; that is how the port is
// checked.
#pragma once

#include "c5x_core.h"
#include "i960_core.h"

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace mica {

constexpr uint32_t PORTWARE_BASE = 0xFEF00000;
constexpr uint32_t PORTWARE_ENTRY = 0xFEF2CF30;
constexpr int CHANNEL_COUNT = 6;
constexpr int DSP_COUNT = 3;
constexpr uint32_t C53_CLOCK_HZ = 40000000;

// The Cisco ASIC's i960 side, at 0x800000 (tools/mica_asic.py).
// The handshake walk's length; see Asic::Lane.
constexpr unsigned WALK_STEPS = 7;

class Asic {
public:
    static constexpr uint32_t RESET = 0x800000;      // bits 0..2 release DSP 0..2
    static constexpr uint32_t CONFIG = 0x800004;
    static constexpr uint32_t HANDSHAKE = 0x800008;  // one 8-bit lane per DSP
    static constexpr uint32_t WINDOW = 0x800014;     // program aperture >> 11

    static bool covers(uint32_t address) { return address >= 0x800000 && address < 0x801000; }
    uint32_t read(uint32_t address);
    void write(uint32_t address, uint32_t data);

    // Lane `index` as its DSP reads it through port 0x5B.
    uint8_t doorbell(int index) const { return m_lanes[index].doorbell; }
    // A DSP write to port 0x5B. Bits 2 and 6, the i960's doorbells, are
    // write-one-to-clear (inferred, not observed); the other bits raise the
    // matching input bits of the lane at 0x800008 for the i960 to find.
    void dsp_write(int index, uint16_t bits);

    bool released(int index) const { return m_reset & (1u << index); }
    uint32_t reset_register() const { return m_reset; }
    uint32_t window() const { return m_window; }

private:
    // One DSP's handshake lane. The walk is the power-on test at 0xFEF46BC0,
    // answered here in place of the diagnostic image the C53 would run; after
    // it, bits 2 and 6 are the mailbox doorbells for the lane's two channels,
    // and `raised` is what the DSP has signalled back: per channel (low and
    // high nibble) bit 0 wants transmit data and bit 1 has received data,
    // which the i960's 2 ms tick hands to 0xFEF2F740; bits 3 and 7 are
    // per-DSP. The i960 acknowledges by writing the bits back.
    //
    // Releasing a DSP restarts its lane, and the datapump's release is not
    // followed by a walk, so a lane at step 0 is not walking: it presents
    // `raised`, which a restart sets to the walk's first value, 0xBB.
    struct Lane {
        unsigned step = 0;
        uint8_t doorbell = 0;
        uint8_t raised = 0xBB;
        bool walking() const { return step > 0 && step < WALK_STEPS; }
    };
    Lane m_lanes[DSP_COUNT];
    uint32_t m_reset = 0, m_config = 0, m_window = 0;
};

// The i960JD's on-chip timers and the MMRs the Portware touches
// (tools/mica_i960_jx.py). Only the timers are modelled as hardware.
class JxPeripherals {
public:
    static bool covers(uint32_t address)
    {
        return (address >= 0xFF000300 && address < 0xFF000320) ||
               (address >= 0xFF008000 && address <= 0xFF0085FF);
    }
    uint32_t read(uint32_t address);
    // Returns whether the write changed any state.
    bool write(uint32_t address, uint32_t data);
    // Run both timers forward to `cycle` of their input clock. With
    // `interrupts`, an expiry sets the timer's IPND bit (12 or 13), and the
    // bits IMSK lets through are returned - taken as serviced, so cleared.
    uint32_t advance(uint64_t cycle, bool interrupts);

private:
    struct Timer {
        uint32_t reload = 0, count = 0, mode = 0;
        uint64_t serviced = 0;
        uint64_t expiries = 0;
        void advance(uint64_t cycle);
    };
    Timer m_timers[2];
    uint32_t m_ipnd = 0, m_imsk = 0;
    // Registers written but not modelled, kept so they read back.
    std::vector<std::pair<uint32_t, uint32_t>> m_other;
};

class Board;

// One C53's host port at MMRs 0x50..0x52, and its handshake lane at 0x5B
// (tools/mica_hostport.py). It reads and writes the i960's bus.
class HostPort {
public:
    HostPort(Board &board, int dsp_index) : m_board(board), m_dsp_index(dsp_index) {}

    static bool covers(uint16_t port) { return port == 0x50 || port == 0x51 || port == 0x52 || port == 0x5B; }
    uint16_t read(uint16_t port);
    void write(uint16_t port, uint16_t value);

    uint64_t overreads = 0, unexpected_writes = 0;

private:
    void request(uint16_t value);

    Board &m_board;
    int m_dsp_index;
    uint16_t m_page = 0;
    std::deque<uint16_t> m_inbound;
    uint32_t m_outbound_address = 0;
    unsigned m_outbound_remaining = 0;
};

// The board's own view of a C53: the core and the host port joined to it.
struct Dsp {
    courier::C5xCore core{courier::C5xCore::Model::C53};
    std::unique_ptr<HostPort> port;
};

class Board final : public I960Bus {
public:
    explicit Board(std::vector<uint8_t> portware);

    // Boot the Portware, bring up DSP 0 and let the datapump announce itself,
    // then attach the firmware's AT terminals: Module.boot() in mica_at.py.
    void boot();
    // Whether boot() attaches each channel's AT terminal (host command 0x2B,
    // IOS's `modem at-mode`), as Module.boot() does. On by default, so boots
    // match the Python harness; a channel in AT mode gives its DTE side to
    // the console session.
    void set_at_mode_on_boot(bool enabled) { m_at_mode_on_boot = enabled; }
    // Run the i960 on by `instructions`, with the C53s interleaved and the
    // timers following the audio clock: Module.run().
    void run(uint64_t instructions);

    // The IOS -> i960 queue (tools/mica_host.py). Each returns false, having
    // sent nothing, while the channel's queue still holds a message.
    bool send(int channel, const std::vector<uint16_t> &words, uint16_t header);
    bool host_command(int channel, uint8_t opcode, uint8_t parameter = 0,
                      const std::vector<uint16_t> &extra = {});
    bool dsp_command(int channel, uint16_t command, const std::vector<uint16_t> &body);
    bool configure_call(int channel, bool originate, uint16_t signaling = 0,
                        uint16_t tone_detect = 0);
    int enter_at_mode_all();
    // The channel's state handler, the word at +0x10 of its structure.
    uint32_t channel_handler(int channel);

    // The i960 -> IOS queue: take its message, if one is waiting, as IOS
    // does, and clear the header so the module can post the next. `words`
    // gets the header, then the high byte's count of words after it.
    bool take_message(int channel, std::vector<uint16_t> &words);

    // The channel's two character rings, what IOS reads and writes for its
    // TTY line: the AT console's in command mode, and online the data tasks'
    // (channel init at 0xFEF2D264 points the receive task at the output ring
    // and the transmit task at the input ring). Each returns the bytes moved,
    // no more than the ring holds or has room for.
    size_t dte_write(int channel, const uint8_t *data, size_t size);
    size_t dte_read(int channel, uint8_t *data, size_t size);

    I960Core &cpu() { return m_cpu; }
    courier::C5xCore &dsp(int index = 0) { return m_dsps.at(index)->core; }
    uint64_t executed() const { return m_executed; }
    // Retire the Portware's idle scheduler passes without executing them
    // (see I960Core::idle_ip). On by default; the output is the same either
    // way, which is what --no-idle-skip exists to show.
    void set_idle_skip(bool enabled);
    uint64_t idle_skipped() const { return m_cpu.idle_skipped(); }
    // Deliver the Jx timer interrupts: the 2 ms tick that polls the ASIC and
    // moves each channel's data between its DSP and the host rings, and the
    // scheduler's watchdog. On by default. Off is the Python harness, which
    // has no interrupts, and whose calls this then matches byte for byte.
    void set_interrupts(bool enabled) { m_interrupts = enabled; }
    uint64_t ticks() const { return m_ticks; }
    uint64_t watchdogs() const { return m_watchdogs; }

    // Diagnostics: called with each word a C53 writes into i960 memory
    // through its host port (tools like mica_trace watch the mailbox).
    std::function<void(int dsp, uint32_t address, uint16_t value)> on_dsp_write;
    // Diagnostics: called with each block a C53 asks to read through its
    // host port, before the words are fetched.
    std::function<void(int dsp, uint32_t address, unsigned count)> on_dsp_read;
    // Diagnostics: called after each interleave slice of run().
    std::function<void()> on_slice;

    uint32_t bus_read(uint32_t address, int size);
    void bus_write(uint32_t address, int size, uint32_t data);

    uint8_t read_byte(uint32_t a) override { return uint8_t(bus_read(a, 1)); }
    uint16_t read_word(uint32_t a) override { return uint16_t(bus_read(a, 2)); }
    uint32_t read_dword(uint32_t a) override { return bus_read(a, 4); }
    void write_byte(uint32_t a, uint8_t d) override { bus_write(a, 1, d); }
    void write_word(uint32_t a, uint16_t d) override { bus_write(a, 2, d); }
    void write_dword(uint32_t a, uint32_t d) override { bus_write(a, 4, d); }

private:
    // The three spans of storage, in the order they are tried. A fixed array
    // of base, size and pointer, because resolve() is on every i960 access.
    struct Region {
        uint32_t base, size;
        uint8_t *bytes;
    };

    uint8_t *resolve(uint32_t address, int size);
    uint64_t run_to_release(uint64_t limit);
    void attach_dsp(int dsp_index);
    uint64_t run_downloaders(uint64_t steps, uint64_t chunk);
    uint64_t timer_cycle();
    void advance_timers(uint64_t cycle);
    void check_stop(I960Stop stop);

    std::vector<uint8_t> m_portware, m_low_ram, m_board_ram;
    Region m_regions[3];
    I960Core m_cpu{*this};
    Asic m_asic;
    JxPeripherals m_jx;
    std::vector<std::unique_ptr<Dsp>> m_dsps;
    uint64_t m_executed = 0;
    // Set by any bus write that changes storage or device state; the idle
    // fast-forward asks for it, and clears it, at each scheduler pass.
    bool m_dirty = false;
    bool m_at_mode_on_boot = true;
    bool m_interrupts = true;
    uint64_t m_ticks = 0, m_watchdogs = 0;
    // (i960 timer cycle, C53 cycle) when the C53 was linked; see timer_cycle().
    bool m_timer_linked = false;
    uint64_t m_timer_start = 0, m_dsp_start = 0;

    friend class HostPort;
};

}  // namespace mica
