// SPDX-License-Identifier: BSD-3-Clause
// The MICA board model; see mica_board.h. The comments here are the short
// form - the Python files each part was ported from carry the evidence.
#include "mica_board.h"

#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace mica {

namespace {

// Board memory, as mica_at.py maps it: the Portware image, low RAM and the
// board RAM that holds the stacks.
constexpr uint32_t LOW_RAM_BASE = 0x00000000, LOW_RAM_SIZE = 0x00010000;
constexpr uint32_t BOARD_RAM_BASE = 0xFE000000, BOARD_RAM_SIZE = 0x00400000;
constexpr uint32_t STACK = 0xFE100000;
// The boot ROM's processor control block is not in the Portware, so the board
// supplies one in board RAM, which the Portware never touches. Only the
// interrupt table (+20) matters: the Portware's is at 0xFEF53020 - it indexes
// vector entries as 0xFEF53024[vector - 8], and vector 8's entry, at
// 0xFEF53044, is the first of its default handler 0xFEF2CF20. The interrupt
// stack (+24) is unused: the Portware sets PC's interrupted-state bit at its
// entry (0xFEF2CF68), so interrupts nest on the stack in use.
constexpr uint32_t PRCB = 0xFE3FF000;
constexpr uint32_t INTERRUPT_TABLE = 0xFEF53020;
constexpr uint32_t INTERRUPT_STACK = 0xFE3F0000;
// The timers' vectors. No code writes IMAP2, so they come from the handlers
// the table holds. 0x22 is the tick, 0xFEF2D570: TMR1 reloads at 0x1388, 2 ms
// of the 2.5 MHz timer clock, and the handler takes 2 from a millisecond
// count at 0x30, reloading 1000 and counting seconds at 0x2C; it polls the
// ASIC. 0x12 is the watchdog, 0xFEF2D450, which saves the registers over
// 0xDEADBEEF and writes 3 at 0xFEF03406: the scheduler reloads TCR0 with
// 0x4030D4 (1.68 s) on every pass, so TMR0 expires only if a pass stalls.
constexpr int TMR0_VECTOR = 0x12, TMR1_VECTOR = 0x22;
constexpr uint32_t IPND_TMR0 = 1u << 12, IPND_TMR1 = 1u << 13;
constexpr uint32_t SCHEDULER_LOOP = 0xFEF2D0C4;

// Instruction budgets from mica_at.py.
constexpr uint64_t BOOT_INSTRUCTIONS = 20000000;
constexpr uint64_t SETTLE_INSTRUCTIONS = 5000000;
constexpr uint64_t ANNOUNCE_INSTRUCTIONS = 1000000;
constexpr uint64_t RELEASE_LIMIT = 30000000;
constexpr uint64_t SLICE = 200000;
// With a DSP attached the slice is the interleave: one i960 instruction to
// one C53 instruction, fine enough for the mailbox handshake between them.
constexpr uint64_t LINK_SLICE = 2000;
constexpr uint64_t DOWNLOADER_STEPS = 4000000;

// The Jx timers' input: the firmware divides by eight and counts 2,500,000
// ticks to the second, so the input is the i960JD's 20 MHz bus clock.
constexpr uint64_t TIMER_INPUT_HZ = 8 * 0x2625A0;

// The ASIC handshake walk (mica_asic.py): what each lane presents, and the
// answer that advances it. Reads are masked with 0xBB, so bits 2 and 6 are
// the acknowledge outputs and, once the walk is over, the doorbells.
constexpr uint8_t INPUT_MASK = 0xBB;
constexpr uint8_t WALK[][2] = {
    {0xBB, 0xFF}, {0x80, 0xC0}, {0x20, 0x60}, {0x10, 0x50},
    {0x08, 0x0C}, {0x02, 0x06}, {0x01, 0x05},
};
static_assert(WALK_STEPS == sizeof(WALK) / sizeof(WALK[0]));
constexpr uint8_t FINAL_PRESENT = 0xBB;

// The Jx timer unit: two timers sixteen bytes apart.
constexpr uint32_t TIMER_BASE = 0xFF000300;
constexpr uint32_t TRR = 0x0, TCR = 0x4, TMR = 0x8;
constexpr uint32_t TMR_TC = 1u << 0, TMR_ENABLE = 1u << 1, TMR_RELOAD = 1u << 2;
constexpr uint32_t IPND = 0xFF008500, IMSK = 0xFF008504;

// The C53 host port (mica_hostport.py). @51 indexes the 512K at 0xFEF80000
// in 0x800-byte pages by its low eight bits.
constexpr uint16_t HP_STATUS = 0x50, HP_PAGE = 0x51, HP_DATA = 0x52, HP_DOORBELL = 0x5B;
constexpr uint16_t HP_READY = 0x0080;
constexpr uint16_t HP_WRITE_DIRECTION = 0x8000;
constexpr uint16_t HP_OFFSET_MASK = 0x03FF;
constexpr unsigned HP_COUNT_SHIFT = 11;
constexpr uint32_t HP_REGION_BASE = 0xFEF80000;
constexpr uint32_t HP_PAGE_BYTES = 0x800;

// The link (mica_link.py): the page the ASIC maps to program 0x4000 for the
// downloader, and how the C53 is started on it.
constexpr uint32_t DOWNLOADER = 0xFEFC6800;
constexpr uint16_t WINDOW_ORIGIN = 0x4000;
constexpr uint16_t SARAM_DATA = 0x0800;
constexpr uint16_t PMST_OVLY_MPMC = 0x28;
constexpr uint16_t DOWNLOADER_COPY_SOURCE = 0x400C;
constexpr unsigned IRQ_RINT = 4;
constexpr uint16_t RINT_VECTOR = 0x000A;

// The IOS side (mica_host.py).
constexpr uint32_t CHANNEL_STRUCT_BASE = 0xFEFC0BD0, CHANNEL_STRUCT_STRIDE = 0x3D4;
constexpr uint32_t HOST_RX_BASE = 0xFEF00404, HOST_QUEUE_STRIDE = 0x800;
constexpr uint8_t HOST_SET_OPTION = 0x07;
constexpr uint8_t HOST_ENTER_AT_MODE = 0x2B;
constexpr uint8_t HOST_ENTER_CALL_SETUP = 0x2A;
constexpr uint8_t HOST_DSP_COMMAND = 0x26;
constexpr uint8_t HOST_OPTION_LINK_INITIATE = 0x01;
constexpr uint8_t HOST_OPTION_SIGNALING = 0x23;
constexpr uint8_t HOST_OPTION_TONE_DETECT = 0x24;

// The module -> host queue, 0x3000 above the other (mica_host.py).
constexpr uint32_t HOST_TX_BASE = 0xFEF03404;
// The rings (mica_at.py): a 16-bit write index, a 16-bit read index and 1024
// bytes, 0x800 apart per channel like the queues that follow them.
constexpr uint32_t RING_IN_BASE = 0xFEF00000, RING_OUT_BASE = 0xFEF03000, RING_STRIDE = 0x800;
constexpr uint32_t RING_WRITE = 0, RING_READ = 2, RING_DATA = 4, RING_MASK = 0x3FF;
// A message's words follow the header; more than this is not a message.
constexpr unsigned HOST_MESSAGE_MAX_WORDS = 0x40;

uint32_t channel_struct(int channel) { return CHANNEL_STRUCT_BASE + channel * CHANNEL_STRUCT_STRIDE; }
uint32_t host_rx(int channel) { return HOST_RX_BASE + channel * HOST_QUEUE_STRIDE; }
uint32_t host_tx(int channel) { return HOST_TX_BASE + channel * HOST_QUEUE_STRIDE; }

}  // namespace

// -- the ASIC ---------------------------------------------------------------

uint32_t Asic::read(uint32_t address)
{
    switch(address) {
    case HANDSHAKE: {
        uint32_t value = 0;
        for(int index = 0; index < DSP_COUNT; ++index) {
            if(!released(index))
                continue;
            const Lane &lane = m_lanes[index];
            const uint8_t present = lane.walking() ? WALK[lane.step][0] : lane.raised;
            value |= uint32_t(present) << (index * 8);
        }
        return value;
    }
    case RESET: return m_reset;
    case CONFIG: return m_config;
    case WINDOW: return m_window;
    default: return 0;
    }
}

void Asic::write(uint32_t address, uint32_t data)
{
    switch(address) {
    case HANDSHAKE:
        for(int index = 0; index < DSP_COUNT; ++index) {
            const uint8_t byte = uint8_t(data >> (index * 8));
            if(!released(index) || !byte)
                continue;
            Lane &lane = m_lanes[index];
            // In the walk every answer carries an input bit. Otherwise a
            // doorbell carries nothing but bits 2 and 6, input bits written
            // back acknowledge what the DSP raised, and 0xFF - the walk's
            // first answer, never an acknowledgement - starts the walk.
            if(lane.walking()) {
                if(byte & INPUT_MASK) {
                    if(byte == WALK[lane.step][1] && ++lane.step == WALK_STEPS)
                        lane.raised = FINAL_PRESENT;
                } else {
                    lane.doorbell |= byte;
                }
            } else if(byte == WALK[0][1]) {
                lane.step = 1;
            } else {
                lane.raised &= uint8_t(~(byte & INPUT_MASK));
                lane.doorbell |= uint8_t(byte & ~INPUT_MASK);
            }
        }
        return;
    case RESET: {
        const uint32_t previous = m_reset;
        m_reset = data & 0xFF;
        // Releasing a DSP restarts it, which puts its lane back at the start
        // of the walk.
        for(int index = 0; index < DSP_COUNT; ++index) {
            const uint32_t bit = 1u << index;
            if((data & bit) && !(previous & bit))
                m_lanes[index] = Lane{};
        }
        return;
    }
    case CONFIG: m_config = data; return;
    case WINDOW: m_window = data; return;
    default: return;
    }
}

void Asic::dsp_write(int index, uint16_t bits)
{
    Lane &lane = m_lanes[index];
    lane.doorbell &= uint8_t(~(bits & ~INPUT_MASK));
    lane.raised |= uint8_t(bits & INPUT_MASK);
}

// -- the Jx peripherals -----------------------------------------------------

void JxPeripherals::Timer::advance(uint64_t cycle)
{
    // Driven by cycles, not instructions: a timer ticked per instruction runs
    // slow by the cycles per instruction, and the firmware notices.
    const int64_t elapsed = int64_t(cycle - serviced);
    serviced = cycle;
    if(!(mode & TMR_ENABLE) || elapsed <= 0)
        return;
    const uint64_t divisor = 1u << ((mode >> 4) & 3);
    const uint64_t ticks = uint64_t(elapsed) / divisor;
    if(!ticks)
        return;
    if(ticks < count) {
        count -= uint32_t(ticks);
        return;
    }
    // Past zero: latch terminal count, and reload if asked to.
    ++expiries;
    mode |= TMR_TC;
    if((mode & TMR_RELOAD) && reload) {
        const uint64_t remaining = ticks - count;
        count = uint32_t(reload - remaining % reload);
    } else {
        count = 0;
        mode &= ~TMR_ENABLE;
    }
}

uint32_t JxPeripherals::advance(uint64_t cycle, bool interrupts)
{
    for(int index = 0; index < 2; ++index) {
        Timer &timer = m_timers[index];
        const uint64_t before = timer.expiries;
        timer.advance(cycle);
        if(interrupts && timer.expiries != before)
            m_ipnd |= IPND_TMR0 << index;
    }
    const uint32_t taken = m_ipnd & m_imsk & (IPND_TMR0 | IPND_TMR1);
    m_ipnd &= ~taken;
    return taken;
}

uint32_t JxPeripherals::read(uint32_t address)
{
    if(address >= TIMER_BASE && address < TIMER_BASE + 0x20) {
        const Timer &timer = m_timers[(address - TIMER_BASE) / 0x10];
        switch((address - TIMER_BASE) % 0x10) {
        case TRR: return timer.reload;
        case TCR: return timer.count;
        case TMR: return timer.mode;
        default: break;
        }
    }
    if(address == IPND) return m_ipnd;
    if(address == IMSK) return m_imsk;
    for(const auto &[where, value] : m_other)
        if(where == address)
            return value;
    return 0;
}

bool JxPeripherals::write(uint32_t address, uint32_t data)
{
    auto store = [](uint32_t &where, uint32_t value) {
        const bool changed = where != value;
        where = value;
        return changed;
    };
    if(address >= TIMER_BASE && address < TIMER_BASE + 0x20) {
        Timer &timer = m_timers[(address - TIMER_BASE) / 0x10];
        switch((address - TIMER_BASE) % 0x10) {
        case TRR: return store(timer.reload, data);
        case TCR: return store(timer.count, data);
        // Writing one to the terminal-count bit clears it.
        case TMR: return store(timer.mode, (data & ~TMR_TC) | (timer.mode & ~data & TMR_TC));
        default: return false;
        }
    }
    if(address == IPND) return store(m_ipnd, data);
    if(address == IMSK) return store(m_imsk, data);
    for(auto &[where, value] : m_other)
        if(where == address)
            return store(value, data);
    m_other.emplace_back(address, data);
    return true;
}

// -- the C53 host port ------------------------------------------------------

uint16_t HostPort::read(uint16_t port)
{
    switch(port) {
    case HP_STATUS:
        // Always ready: nothing established says when the ASIC is busy.
        return HP_READY | (m_dsp_index & 3);
    case HP_DATA:
        if(!m_inbound.empty()) {
            const uint16_t word = m_inbound.front();
            m_inbound.pop_front();
            return word;
        }
        ++overreads;
        return 0;
    case HP_PAGE: return m_page;
    case HP_DOORBELL: return m_board.m_asic.doorbell(m_dsp_index);
    default: return 0;
    }
}

void HostPort::write(uint16_t port, uint16_t value)
{
    switch(port) {
    case HP_DOORBELL: m_board.m_asic.dsp_write(m_dsp_index, value); return;
    case HP_PAGE: m_page = value; return;
    case HP_STATUS: request(value); return;
    case HP_DATA:
        if(m_outbound_remaining) {
            if(m_board.on_dsp_write)
                m_board.on_dsp_write(m_dsp_index, m_outbound_address, value);
            m_board.bus_write(m_outbound_address, 2, value);
            m_outbound_address += 2;
            --m_outbound_remaining;
        } else {
            ++unexpected_writes;
        }
        return;
    default: return;
    }
}

// A word written to @50: word offset, count - 1 above bit 11, and 0x8000
// when the DSP writes i960 memory rather than reading it.
void HostPort::request(uint16_t value)
{
    const unsigned offset = value & HP_OFFSET_MASK;
    const unsigned count = ((value & ~HP_WRITE_DIRECTION) >> HP_COUNT_SHIFT) + 1;
    const uint32_t address = HP_REGION_BASE + (m_page & 0xFF) * HP_PAGE_BYTES + offset * 2;
    if(value & HP_WRITE_DIRECTION) {
        m_outbound_address = address;
        m_outbound_remaining = count;
    } else {
        if(m_board.on_dsp_read)
            m_board.on_dsp_read(m_dsp_index, address, count);
        m_inbound.clear();
        for(unsigned i = 0; i < count; ++i)
            m_inbound.push_back(uint16_t(m_board.bus_read(address + i * 2, 2)));
    }
}

// -- the board --------------------------------------------------------------

Board::Board(std::vector<uint8_t> portware)
    : m_portware(std::move(portware)), m_low_ram(LOW_RAM_SIZE), m_board_ram(BOARD_RAM_SIZE)
{
    m_regions[0] = {PORTWARE_BASE, uint32_t(m_portware.size()), m_portware.data()};
    m_regions[1] = {LOW_RAM_BASE, LOW_RAM_SIZE, m_low_ram.data()};
    m_regions[2] = {BOARD_RAM_BASE, BOARD_RAM_SIZE, m_board_ram.data()};
    bus_write(PRCB + 20, 4, INTERRUPT_TABLE);
    bus_write(PRCB + 24, 4, INTERRUPT_STACK);
    m_cpu.reset_at(PORTWARE_ENTRY, 0, PRCB);
    m_cpu.set_reg(I960_FP, STACK);
    m_cpu.set_reg(I960_SP, STACK + 64);
    set_idle_skip(true);
}

// The scheduler at 0xFEF2D0C4 walks the twelve task blocks, calls each one's
// handler - the null handler 0xFEF2CF10 for every idle task - and charges
// the elapsed TCR0 against its budget. During a call it is about 98% of the
// i960's instructions, and a pass with no work changes nothing: TCR0 moves
// only between slices, when the timers are advanced, and nothing else
// touches the bus while the i960 runs.
void Board::set_idle_skip(bool enabled)
{
    m_cpu.idle_ip = enabled ? SCHEDULER_LOOP : 0xFFFFFFFF;
    m_cpu.idle_quiet = [this] {
        const bool quiet = !m_dirty;
        m_dirty = false;
        return quiet;
    };
}

uint8_t *Board::resolve(uint32_t address, int size)
{
    for(const Region &region : m_regions) {
        const uint32_t offset = address - region.base;
        if(offset >= region.size)
            continue;
        if(offset + size > region.size)
            return nullptr;     // straddles the end of a region
        return region.bytes + offset;
    }
    return nullptr;
}

// Fixed-size copies: a variable-length memcpy here is a library call per
// access, and this is every load, store and fetch the i960 makes.
uint32_t Board::bus_read(uint32_t address, int size)
{
    if(const uint8_t *p = resolve(address, size)) {
        // Hosts running this are little-endian.
        switch(size) {
        case 1: return *p;
        case 2: { uint16_t v; std::memcpy(&v, p, 2); return v; }
        default: { uint32_t v; std::memcpy(&v, p, 4); return v; }
        }
    }
    if(Asic::covers(address))
        return m_asic.read(address);
    if(JxPeripherals::covers(address))
        return m_jx.read(address);
    return 0;
}

void Board::bus_write(uint32_t address, int size, uint32_t data)
{
    if(uint8_t *p = resolve(address, size)) {
        if(std::memcmp(p, &data, size)) {       // little-endian: the low bytes
            std::memcpy(p, &data, size);
            m_dirty = true;
        }
        return;
    }
    if(Asic::covers(address)) {
        m_asic.write(address, data);
        m_dirty = true;
    } else if(JxPeripherals::covers(address)) {
        m_dirty |= m_jx.write(address, data);
    }
}

void Board::check_stop(I960Stop stop)
{
    if(stop == I960Stop::Steps)
        return;
    char message[160];
    std::snprintf(message, sizeof(message), "the i960 stopped (%d) at %08x %s",
                  int(stop), m_cpu.ip(), m_cpu.trap_message().c_str());
    throw std::runtime_error(message);
}

// Run the i960 until it releases the DSPs onto the downloader page. This is
// a deadline: the firmware reuses the payload's memory later in its boot.
uint64_t Board::run_to_release(uint64_t limit)
{
    uint64_t executed = 0;
    while(executed < limit) {
        uint64_t ran = 0;
        m_cpu.run(100000, &ran);
        executed += ran;
        advance_timers(m_cpu.cycles());
        if((m_asic.reset_register() & 7) && (uint64_t(m_asic.window()) << 11) == DOWNLOADER)
            return executed;
    }
    throw std::runtime_error("the i960 never released the DSPs onto the downloader page");
}

// Build a C53 on the downloader page the ASIC is showing (attach_dsp in
// mica_link.py), and leave it at the window origin.
void Board::attach_dsp(int dsp_index)
{
    uint8_t page[0x800];
    for(uint32_t i = 0; i < sizeof(page); ++i)
        page[i] = uint8_t(bus_read(DOWNLOADER + i, 1));
    uint16_t words[0x400];
    for(unsigned i = 0; i < 0x400; ++i)
        words[i] = uint16_t(page[i * 2] | (page[i * 2 + 1] << 8));

    auto dsp = std::make_unique<Dsp>();
    courier::C5xCore &core = dsp->core;
    // GREG selects between a C53's two channels by making data 0x8000..0xFFFF
    // global or local, so the global memory has to be separate storage.
    core.set_separate_global_memory(true);
    // Nothing here reads the Courier's per-instruction probes.
    core.set_step_probes(false);
    const uint16_t blank[0x10] = {};
    core.load_program(blank, 0x10, 0x0000);
    core.set_mpmc_pin(1);
    core.reset();
    // The downloader sets PMST.RAM with its third instruction, so it has to
    // run from SARAM. Put the page there - reachable only through data space
    // with OVLY set, hence the stub: lacl #28 / samm @07 / lacc #400c - and
    // point ACC at it so the prologue's copy is onto itself.
    const uint16_t stub[4] = {uint16_t(0xB900 | PMST_OVLY_MPMC), 0x8807, 0xBF80, DOWNLOADER_COPY_SOURCE};
    core.load_program(stub, 4, WINDOW_ORIGIN);
    core.set_pc(WINDOW_ORIGIN);
    core.run(3);
    for(unsigned i = 0; i < 0x400; ++i)
        core.set_data(uint16_t(SARAM_DATA + i), words[i]);
    // The external copy is what the first three fetches see.
    core.load_program(words, 0x400, WINDOW_ORIGIN);
    // The window is an aperture, not the DSP's RAM.
    core.set_shared_window(0xFFFF, 0x0000);

    dsp->port = std::make_unique<HostPort>(*this, dsp_index);
    HostPort *port = dsp->port.get();
    courier::C5xCore *self = &core;
    core.set_io_callbacks(
        [port, self](uint16_t number) {
            return HostPort::covers(number) ? port->read(number) : self->io(number);
        },
        [port](uint16_t number, uint16_t value) {
            if(HostPort::covers(number))
                port->write(number, value);
        });

    // RINT is the TDM frame; the datapump's frame-rate check demands 5000
    // cycles a frame, which is a 40 MHz part at 8 kHz.
    // Set the period before arming the first frame deadline.
    core.configure_digital_pcm(true, 0xFF, C53_CLOCK_HZ);
    core.configure_line_frame_interrupt(IRQ_RINT, RINT_VECTOR);
    core.set_pc(WINDOW_ORIGIN);
    m_dsps.push_back(std::move(dsp));
}

// Step the released downloaders and the i960 together until every DSP has
// left the window page (run_downloaders in mica_link.py).
uint64_t Board::run_downloaders(uint64_t steps, uint64_t chunk)
{
    std::vector<bool> active(m_dsps.size(), true);
    size_t remaining = m_dsps.size();
    uint64_t executed = 0;
    while(executed < steps) {
        for(size_t index = 0; index < m_dsps.size(); ++index) {
            courier::C5xCore &core = m_dsps[index]->core;
            core.run(chunk);
            if(!active[index])
                continue;
            const uint16_t pc = core.state().pc;
            if(pc < WINDOW_ORIGIN || pc >= WINDOW_ORIGIN + 0x400) {
                active[index] = false;
                --remaining;
            }
        }
        executed += chunk;
        m_cpu.run(chunk);
        advance_timers(m_cpu.cycles());
        if(!remaining)
            return executed;
    }
    throw std::runtime_error("the downloader never left the window page");
}

// Where the Jx timers' input clock has got to. Alone the i960 is its own
// clock; once a C53 is linked the audio is, because the C53's cycles are
// exact against its 8 kHz frames and the i960's per-instruction costs are
// not.
uint64_t Board::timer_cycle()
{
    if(m_dsps.empty())
        return m_cpu.cycles();
    const uint64_t dsp = m_dsps.front()->core.state().cycles;
    if(!m_timer_linked) {
        m_timer_linked = true;
        m_timer_start = m_cpu.cycles();
        m_dsp_start = dsp;
    }
    return m_timer_start + uint64_t((unsigned __int128)(dsp - m_dsp_start) * TIMER_INPUT_HZ / C53_CLOCK_HZ);
}

// Between slices, so an interrupt is taken at the start of the next one and
// nothing interrupts a slice: the idle fast-forward depends on that.
void Board::advance_timers(uint64_t cycle)
{
    const uint32_t taken = m_jx.advance(cycle, m_interrupts);
    if(taken & IPND_TMR0) {
        m_cpu.request_interrupt(TMR0_VECTOR);
        ++m_watchdogs;
    }
    if(taken & IPND_TMR1) {
        m_cpu.request_interrupt(TMR1_VECTOR);
        ++m_ticks;
    }
}

void Board::run(uint64_t instructions)
{
    const uint64_t slice = m_dsps.empty() ? SLICE : LINK_SLICE;
    const uint64_t target = m_executed + instructions;
    while(m_executed < target) {
        for(auto &dsp : m_dsps)
            dsp->core.run(slice);
        uint64_t ran = 0;
        const I960Stop stop = m_cpu.run(slice, &ran);
        m_executed += ran;
        advance_timers(timer_cycle());
        check_stop(stop);
        if(on_slice)
            on_slice();
    }
}

void Board::boot()
{
    m_executed += run_to_release(RELEASE_LIMIT);
    attach_dsp(0);
    m_executed += run_downloaders(DOWNLOADER_STEPS, LINK_SLICE);
    run(ANNOUNCE_INSTRUCTIONS);
    if(m_executed < BOOT_INSTRUCTIONS)
        run(BOOT_INSTRUCTIONS - m_executed);
    if(m_at_mode_on_boot)
        enter_at_mode_all();
    run(SETTLE_INSTRUCTIONS);
}

// -- the IOS side -----------------------------------------------------------

bool Board::send(int channel, const std::vector<uint16_t> &words, uint16_t header)
{
    const uint32_t queue = host_rx(channel);
    if(bus_read(queue, 2))
        return false;
    for(size_t index = 0; index < words.size(); ++index)
        bus_write(uint32_t(queue + 2 + index * 2), 2, words[index]);
    // The header goes last: it is what makes the message visible.
    bus_write(queue, 2, header);
    return true;
}

// One command; the header counts commands, not words (0xF388CC).
bool Board::host_command(int channel, uint8_t opcode, uint8_t parameter,
                         const std::vector<uint16_t> &extra)
{
    std::vector<uint16_t> words{uint16_t((parameter << 8) | opcode)};
    words.insert(words.end(), extra.begin(), extra.end());
    return send(channel, words, 1);
}

// IOS command 0x26: a transparent path into the channel's DSP command builder.
bool Board::dsp_command(int channel, uint16_t command, const std::vector<uint16_t> &body)
{
    std::vector<uint16_t> extra{command};
    extra.insert(extra.end(), body.begin(), body.end());
    return host_command(channel, HOST_DSP_COMMAND, uint8_t(body.size()), extra);
}

// The IOS driver's order: options 0x23, 0x24 and 0x01, then 0x2A.
bool Board::configure_call(int channel, bool originate, uint16_t signaling, uint16_t tone_detect)
{
    const std::vector<uint16_t> words{
        uint16_t((HOST_OPTION_SIGNALING << 8) | HOST_SET_OPTION), signaling,
        uint16_t((HOST_OPTION_TONE_DETECT << 8) | HOST_SET_OPTION), tone_detect,
        uint16_t((HOST_OPTION_LINK_INITIATE << 8) | HOST_SET_OPTION), uint16_t(originate ? 1 : 0),
        HOST_ENTER_CALL_SETUP,
    };
    return send(channel, words, 4);
}

int Board::enter_at_mode_all()
{
    int started = 0;
    for(int channel = 0; channel < CHANNEL_COUNT; ++channel)
        started += host_command(channel, HOST_ENTER_AT_MODE);
    return started;
}

uint32_t Board::channel_handler(int channel)
{
    return bus_read(channel_struct(channel) + 0x10, 4);
}

bool Board::take_message(int channel, std::vector<uint16_t> &words)
{
    const uint32_t queue = host_tx(channel);
    const uint16_t header = uint16_t(bus_read(queue, 2));
    words.clear();
    if(!header)
        return false;
    words.push_back(header);
    const unsigned count = std::min<unsigned>(header >> 8, HOST_MESSAGE_MAX_WORDS);
    for(unsigned i = 1; i <= count; ++i)
        words.push_back(uint16_t(bus_read(queue + i * 2, 2)));
    bus_write(queue, 2, 0);
    return true;
}

size_t Board::dte_write(int channel, const uint8_t *data, size_t size)
{
    const uint32_t ring = RING_IN_BASE + channel * RING_STRIDE;
    uint32_t write = bus_read(ring + RING_WRITE, 2) & RING_MASK;
    const uint32_t read = bus_read(ring + RING_READ, 2) & RING_MASK;
    const size_t room = (read - write - 1) & RING_MASK;
    const size_t count = std::min(size, room);
    for(size_t i = 0; i < count; ++i) {
        bus_write(ring + RING_DATA + write, 1, data[i]);
        write = (write + 1) & RING_MASK;
    }
    // The index last, as the firmware's own producer does.
    if(count)
        bus_write(ring + RING_WRITE, 2, write);
    return count;
}

size_t Board::dte_read(int channel, uint8_t *data, size_t size)
{
    const uint32_t ring = RING_OUT_BASE + channel * RING_STRIDE;
    const uint32_t write = bus_read(ring + RING_WRITE, 2) & RING_MASK;
    uint32_t read = bus_read(ring + RING_READ, 2) & RING_MASK;
    size_t count = 0;
    while(read != write && count < size) {
        data[count++] = uint8_t(bus_read(ring + RING_DATA + read, 1));
        read = (read + 1) & RING_MASK;
    }
    if(count)
        bus_write(ring + RING_READ, 2, read);
    return count;
}

}  // namespace mica
