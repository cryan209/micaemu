// SPDX-License-Identifier: BSD-3-Clause
// Standalone Intel i960 core. Opcode implementation adapted from MAME's
// BSD-3-Clause i960 core, copyright Farfetch'd and R. Belmont.
//
// Differences from the MAME core, and why:
//
//   * The MAME device scaffolding is gone. Memory is reached through a bus
//     interface the harness supplies, because the MICA board's interesting
//     addresses are not RAM: the Cisco ASIC window at 0x800000, the DSP boot
//     aperture and the i960 side of the C53 host port all have to be modelled
//     as devices rather than storage.
//
//   * The Model 2 burst-stall machinery is dropped. It models that board's
//     bus wait states, which this board does not have, and it is the only
//     reason the MAME core carries the `_flags` access variants.
//
//   * Floating point is dropped. The part here is an i960JD, which has no
//     FPU; the Kx-only FP opcodes raise an unimplemented-opcode trap. The
//     `sinrl`/`atanrl`/`logbnrl` that appear in mica-i960.asm are objdump
//     decoding ASCII strings as code (0x41 0x76 0x61 0x69 = "Avai"), not
//     firmware FP use.
//
//   * The Jx instructions the MAME core lacks are added, because the firmware
//     leans on them: the conditional add/subtract/select family (addoe, addog,
//     suboe, sele and friends - over 1100 uses), atadd/atmod, bswap, eshro,
//     extract/modify, modtc, and the intdis/inten/intctl/icctl/dcctl/sysctl
//     control instructions. intdis/inten alone appear 620 times.
//
//   * Reset does not have to cold-boot from an IBR. The Portware is not a ROM
//     image: IOS downloads it and a board boot ROM enters it, and 0xFEFFFF00
//     in mica-portware-map.bin is data rather than an Initialization Boot
//     Record. So the boot state (IP, SAT, PRCB, FP/SP) can be set explicitly.
//     reset_from_imi() keeps the MAME behaviour for the cold-boot case.
//
//   * Anything the core does not implement raises a trap that stops execution
//     and reports the opcode and address, instead of MAME's fatalerror. A
//     reverse-engineering run wants to be told what it hit and keep the
//     machine inspectable.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>

namespace mica {

// Register file indices, matching the MAME core's naming.
enum {
    I960_PFP = 0,   // previous frame pointer
    I960_SP  = 1,   // stack pointer
    I960_RIP = 2,   // return instruction pointer
    I960_FP  = 31,  // frame pointer (g15)
};

// The four external interrupt lines, in the "normal" (non-IAC) mode the
// interrupt control register vectors.
enum { I960_IRQ0 = 0, I960_IRQ1 = 1, I960_IRQ2 = 2, I960_IRQ3 = 3 };

// Why a run stopped. The harness drives the core in bounded slices and asks.
enum class I960Stop {
    Steps,          // the requested step budget ran out
    Trap,           // unimplemented opcode or unsupported operation
    Halt,           // the firmware stopped the processor
    Breakpoint,     // a harness breakpoint was hit
};

// The board outside the CPU. Every access the core makes goes through this,
// so the ASIC, the SRAM, the Portware map and the DSP apertures are all just
// implementations of it. Addresses are physical and little-endian.
struct I960Bus {
    virtual ~I960Bus() = default;
    virtual uint8_t read_byte(uint32_t address) = 0;
    virtual uint16_t read_word(uint32_t address) = 0;
    virtual uint32_t read_dword(uint32_t address) = 0;
    virtual void write_byte(uint32_t address, uint8_t data) = 0;
    virtual void write_word(uint32_t address, uint16_t data) = 0;
    virtual void write_dword(uint32_t address, uint32_t data) = 0;
};

class I960Core {
public:
    explicit I960Core(I960Bus &bus);

    // Boot the way a cold i960 does: SAT, PRCB and the first instruction
    // pointer come from the initial memory image at address 0.
    void reset_from_imi();

    // Boot the way the MICA board does: the boot ROM has already run and hands
    // the Portware an entry point and a process control block.
    void reset_at(uint32_t ip, uint32_t sat, uint32_t prcb);

    // Run up to `steps` instructions. Returns why it stopped; `executed` is
    // filled with the number of instructions actually retired.
    I960Stop run(uint64_t steps, uint64_t *executed = nullptr);

    // Raise or lower one of the four external interrupt lines.
    void set_irq_line(int line, bool asserted);
    // Request an interrupt on `vector`, as the Jx interrupt controller does
    // for a dedicated source such as a timer: taken at the start of the next
    // run() if the processor's priority allows it then, otherwise left
    // pending in the interrupt table for inten, intctl, modpc or a return
    // from an interrupt to deliver.
    void request_interrupt(int vector);

    uint32_t ip() const { return m_IP; }
    void set_ip(uint32_t ip) { m_IP = ip; }
    uint32_t reg(int index) const { return m_r[index & 0x1f]; }
    void set_reg(int index, uint32_t value) { m_r[index & 0x1f] = value; }
    uint32_t ac() const { return m_AC; }
    uint32_t pc() const { return m_PC; }
    uint32_t sat() const { return m_SAT; }
    uint32_t prcb() const { return m_PRCB; }
    uint64_t instructions() const { return m_instructions; }
    // Cycle counts carried over from the MAME core's per-instruction figures.
    // They are approximate, but the C53 side has already shown that a timer
    // driven by instructions rather than cycles gets a firmware self-check
    // wrong, so the count is kept rather than discarded.
    uint64_t cycles() const { return m_cycles; }

    // Set after a run returns Trap: what was hit, and where.
    const std::string &trap_message() const { return m_trap_message; }
    uint32_t trap_address() const { return m_trap_address; }
    uint32_t trap_opcode() const { return m_trap_opcode; }

    // Called before each instruction, for tracing. Returning false stops the
    // run with I960Stop::Breakpoint.
    std::function<bool(uint32_t ip, uint32_t opcode)> on_instruction;

    // Idle fast-forward. A firmware idle loop that makes a pass through the
    // same code, from the same CPU state, changing nothing, will make the
    // next pass identically - the run is deterministic - so the rest of the
    // run's budget can be retired as whole passes by arithmetic, leaving the
    // CPU exactly where executing them would.
    //
    // `idle_ip` is the top of the loop. At each arrival there the core
    // compares its whole architectural state with the previous arrival's and
    // asks `idle_quiet` whether anything outside the CPU - memory, devices -
    // changed in between; the harness answers, and restarts its record. Only
    // when both say nothing changed are passes skipped. Arrivals are compared
    // within one run() call only, because between calls the harness may
    // change anything. Skipped passes do not call on_instruction.
    uint32_t idle_ip = 0xFFFFFFFF;
    std::function<bool()> idle_quiet;
    uint64_t idle_skipped() const { return m_idle_skipped; }

    // Called for the control instructions the core does not model as state:
    // icctl, dcctl, intctl, sysctl and the IAC messages. The harness can
    // implement the Jx on-chip peripherals on top of these rather than having
    // the core pretend to be a whole chip.
    std::function<void(const char *what, uint32_t a, uint32_t b, uint32_t c)> on_control;

    // Diagnostics the core would otherwise drop: IAC messages it does not act
    // on, interrupt lines left in IAC mode, and so on.
    std::function<void(const std::string &message)> on_log;

    static constexpr int I960_RCACHE_SIZE = 4;

private:
    // Everything that decides what the next instruction does, for the idle
    // fast-forward: registers, the local register cache, and the control and
    // interrupt state. Zero-filled before use, so it compares with memcmp.
    struct Snapshot {
        uint32_t r[0x20];
        uint32_t rcache[I960_RCACHE_SIZE][0x10];
        uint32_t rcache_frame_addr[I960_RCACHE_SIZE];
        int32_t rcache_pos;
        uint32_t SAT, PRCB, PC, AC, IP, PIP, ICR, TC;
        int32_t interrupts_disabled, immediate_irq, immediate_vector, immediate_pri;
        int8_t irq_line_state[4];
    };
    void snapshot(Snapshot &out) const;
    // At idle_ip with `budget` instructions left in this run: returns how
    // many whole passes' worth were retired without executing them.
    uint64_t idle_arrival(uint64_t budget);
    Snapshot m_idle_state;
    bool m_idle_valid = false;
    uint64_t m_idle_instructions = 0, m_idle_cycles = 0, m_idle_skipped = 0;

    I960Bus &m_bus;

    uint32_t m_r[0x20];
    uint32_t m_rcache[I960_RCACHE_SIZE][0x10];
    uint32_t m_rcache_frame_addr[I960_RCACHE_SIZE];
    // How deep in the frame stack we are. 0..I960_RCACHE_SIZE-1 is in-cache;
    // I960_RCACHE_SIZE or more means frames have spilled to memory.
    int32_t m_rcache_pos;

    uint32_t m_SAT, m_PRCB, m_PC, m_AC, m_IP, m_PIP, m_ICR, m_TC;
    bool m_interrupts_disabled;

    int m_immediate_irq, m_immediate_vector, m_immediate_pri;
    int8_t m_irq_line_state[4];

    uint64_t m_instructions;
    uint64_t m_cycles;
    bool m_stop;
    I960Stop m_stop_reason;
    std::string m_trap_message;
    uint32_t m_trap_address, m_trap_opcode;

    // A dword access is aligned when its low two bits are clear; a word when
    // its low bit is. Unaligned accesses are split into bytes, as on hardware.
    static bool dword_aligned(uint32_t a) { return (a & 3) == 0; }
    static bool word_aligned(uint32_t a) { return (a & 1) == 0; }

    void trap(const char *format, ...);
    void note(const char *format, ...);
    static uint32_t sext(uint32_t value, int bits);

    uint32_t read_dword_unaligned(uint32_t address);
    uint16_t read_word_unaligned(uint32_t address);
    void write_dword_unaligned(uint32_t address, uint32_t data);
    void write_word_unaligned(uint32_t address, uint16_t data);

    void send_iac(uint32_t adr);
    uint32_t get_ea(uint32_t opcode);
    uint32_t get_1_ri(uint32_t opcode);
    uint32_t get_2_ri(uint32_t opcode);
    uint64_t get_2_ri64(uint32_t opcode);
    void set_ri(uint32_t opcode, uint32_t val);
    void set_ri2(uint32_t opcode, uint32_t val, uint32_t val2);
    void set_ri64(uint32_t opcode, uint64_t val);
    uint32_t get_1_ci(uint32_t opcode);
    uint32_t get_2_ci(uint32_t opcode);
    uint32_t get_disp(uint32_t opcode);
    uint32_t get_disp_s(uint32_t opcode);
    void cmp_s(int32_t v1, int32_t v2);
    void cmp_u(uint32_t v1, uint32_t v2);
    void concmp_s(int32_t v1, int32_t v2);
    void concmp_u(uint32_t v1, uint32_t v2);
    void bxx(uint32_t opcode, int mask);
    void bxx_s(uint32_t opcode, int mask);
    void fxx(uint32_t opcode, int mask);
    void test(uint32_t opcode, int mask);
    // The Jx conditional arithmetic and select family, which the MAME core
    // does not have. `mask` is the condition code the AC must match.
    void cond_add(uint32_t opcode, int mask, bool is_signed);
    void cond_sub(uint32_t opcode, int mask, bool is_signed);
    void cond_sel(uint32_t opcode, int mask);
    void execute_op(uint32_t opcode);
    // The additions to the MAME core: Jx instructions it lacks, and traps for
    // the Kx floating point it has. Returns true if it consumed the opcode.
    bool execute_reg_ext(uint32_t opcode);
    void take_interrupt(int vector, int lvl);
    void check_immediate_irqs();
    void check_pending_irqs();
    void do_call(uint32_t adr, int type, uint32_t stack);
    void do_ret_0();
    void do_ret();
};

}  // namespace mica
