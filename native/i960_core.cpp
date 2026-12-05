// SPDX-License-Identifier: BSD-3-Clause
// Standalone Intel i960 core, adapted from MAME's BSD-3-Clause i960 core by
// Farfetch'd and R. Belmont. See i960_core.h for what was changed and why,
// and native/LICENSE for the original terms.
#include "i960_core.h"

#include <bit>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace mica {

namespace {
// Condition codes as they sit in the low three bits of AC.
// The low three bits of AC. Only the "no" code needs naming, because it
// is the one the condition test treats differently.
constexpr int CC_NO = 0;
}

I960Core::I960Core(I960Bus &bus)
    : m_bus(bus), m_rcache_pos(0), m_SAT(0), m_PRCB(0), m_PC(0), m_AC(0),
      m_IP(0), m_PIP(0), m_ICR(0xff000000), m_interrupts_disabled(false),
      m_immediate_irq(0), m_immediate_vector(0), m_immediate_pri(0),
      m_instructions(0), m_cycles(0), m_stop(false),
      m_stop_reason(I960Stop::Steps), m_trap_address(0), m_trap_opcode(0)
{
    std::memset(m_r, 0, sizeof(m_r));
    std::memset(m_rcache, 0, sizeof(m_rcache));
    std::memset(m_rcache_frame_addr, 0, sizeof(m_rcache_frame_addr));
    std::memset(m_irq_line_state, 0, sizeof(m_irq_line_state));
}

uint32_t I960Core::sext(uint32_t value, int bits)
{
    const uint32_t sign = 1u << (bits - 1);
    return (value & (sign - 1)) - (value & sign);
}

void I960Core::trap(const char *format, ...)
{
    char message[256];
    va_list args;
    va_start(args, format);
    std::vsnprintf(message, sizeof(message), format, args);
    va_end(args);

    m_trap_message = message;
    m_trap_address = m_PIP;
    m_trap_opcode = m_bus.read_dword(m_PIP);
    m_stop = true;
    m_stop_reason = I960Stop::Trap;
    // Back up to the faulting instruction so the machine can be inspected at
    // the point of the trap rather than past it.
    m_IP = m_PIP;
}

void I960Core::note(const char *format, ...)
{
    if(!on_log)
        return;

    char message[256];
    va_list args;
    va_start(args, format);
    std::vsnprintf(message, sizeof(message), format, args);
    va_end(args);
    on_log(message);
}

uint32_t I960Core::read_dword_unaligned(uint32_t address)
{
    if (!dword_aligned(address))
        return m_bus.read_byte(address) | m_bus.read_byte(address+1)<<8 | m_bus.read_byte(address+2)<<16 | m_bus.read_byte(address+3)<<24;
    else
        return m_bus.read_dword(address);
}

uint16_t I960Core::read_word_unaligned(uint32_t address)
{
    if (!word_aligned(address))
        return m_bus.read_byte(address) | m_bus.read_byte(address+1)<<8;
    else
        return m_bus.read_word(address);
}

void I960Core::write_dword_unaligned(uint32_t address, uint32_t data)
{
    if (!dword_aligned(address))
    {
        m_bus.write_byte(address, data & 0xff);
        m_bus.write_byte(address+1, (data>>8)&0xff);
        m_bus.write_byte(address+2, (data>>16)&0xff);
        m_bus.write_byte(address+3, (data>>24)&0xff);
    }
    else
    {
        m_bus.write_dword(address, data);
    }
}

void I960Core::write_word_unaligned(uint32_t address, uint16_t data)
{
    if (!word_aligned(address))
    {
        m_bus.write_byte(address, data & 0xff);
        m_bus.write_byte(address+1, (data>>8)&0xff);
    }
    else
    {
        m_bus.write_word(address, data);
    }
}

void I960Core::send_iac(uint32_t adr)
{
    uint32_t iac[4];
    iac[0] = m_bus.read_dword(adr);
    iac[1] = m_bus.read_dword(adr+4);
    iac[2] = m_bus.read_dword(adr+8);
    iac[3] = m_bus.read_dword(adr+12);

    switch(iac[0]>>24) {
    case 0x40:  // generate irq
        note("I960: %x: IAC %08x %08x %08x %08x (generate IRQ)", m_PIP, iac[0], iac[1], iac[2], iac[3]);
        break;
    case 0x41:  // test for pending interrupts
        note("I960: %x: IAC %08x %08x %08x %08x (test for pending interrupts)", m_PIP, iac[0], iac[1], iac[2], iac[3]);
        check_pending_irqs();
        break;
    case 0x80:  // store SAT & PRCB in memory
        m_bus.write_dword(iac[1], m_SAT);
        m_bus.write_dword(iac[1]+4, m_PRCB);
        break;
    case 0x89:  // invalidate internal instruction cache
        note("I960: %x: IAC %08x %08x %08x %08x (invalidate internal instruction cache)", m_PIP, iac[0], iac[1], iac[2], iac[3]);
        // we do not emulate the instruction cache, so this is safe to ignore
        break;
    case 0x8f:  // enable/disable breakpoints
        note("I960: %x: IAC %08x %08x %08x %08x (enable/disable breakpoints)", m_PIP, iac[0], iac[1], iac[2], iac[3]);
        // processor breakpoints are not emulated, safe to ignore
        break;
    case 0x91:  // stop processor
        note("I960: %x: IAC %08x %08x %08x %08x (stop processor)", m_PIP, iac[0], iac[1], iac[2], iac[3]);
        break;
    case 0x92:  // continue initialization
        note("I960: %x: IAC %08x %08x %08x %08x (continue initialization)", m_PIP, iac[0], iac[1], iac[2], iac[3]);
        break;
    case 0x93: // reinit
        m_SAT  = iac[1];
        m_PRCB = iac[2];
        m_IP   = iac[3];
        break;
    default:
        trap("I960: %x: IAC %08x %08x %08x %08x", m_PIP, iac[0], iac[1], iac[2], iac[3]);
    }
}

uint32_t I960Core::get_ea(uint32_t opcode)
{
    int abase = (opcode >> 14) & 0x1f;
    if(!(opcode & 0x00001000)) { // MEMA
        uint32_t offset = opcode & 0x1fff;
        if(!(opcode & 0x2000))
            return offset;
        else
            return m_r[abase]+offset;
    } else {                     // MEMB
        int index = opcode & 0x1f;
        int scale = (opcode >> 7) & 0x7;
        int mode  = (opcode >> 10) & 0xf;
        uint32_t ret;

        switch(mode) {
        case 0x4:
            return m_r[abase];

        case 0x5:   // address of this instruction + the offset dword + 8
            // which in reality is "address of next instruction + the offset dword"
            ret = m_bus.read_dword(m_IP);
            m_IP += 4;
            ret += m_IP;
            return ret;

        case 0x7:
            return m_r[abase] + (m_r[index] << scale);

        case 0xc:
            ret = m_bus.read_dword(m_IP);
            m_IP += 4;
            return ret;

        case 0xd:
            ret = m_bus.read_dword(m_IP) + m_r[abase];
            m_IP += 4;
            return ret;

        case 0xe:
            ret = m_bus.read_dword(m_IP) + (m_r[index] << scale);
            m_IP += 4;
            return ret;

        case 0xf:
            ret = m_bus.read_dword(m_IP) + m_r[abase] + (m_r[index] << scale);
            m_IP += 4;
            return ret;

        default:
            trap("I960: %x: unhandled MEMB mode %x", m_PIP, mode);
            return 0;
        }
    }
}

uint32_t I960Core::get_1_ri(uint32_t opcode)
{
    if(!(opcode & 0x00000800))
        return m_r[opcode & 0x1f];
    else
        return opcode & 0x1f;
}

uint32_t I960Core::get_2_ri(uint32_t opcode)
{
    if(!(opcode & 0x00001000))
        return m_r[(opcode>>14) & 0x1f];
    else
        return (opcode>>14) & 0x1f;
}

uint64_t I960Core::get_2_ri64(uint32_t opcode)
{
    if(!(opcode & 0x00001000))
        return m_r[(opcode>>14) & 0x1f] | ((uint64_t)m_r[((opcode>>14) & 0x1f)+1]<<32);
    else
        return (opcode>>14) & 0x1f;
}

void I960Core::set_ri(uint32_t opcode, uint32_t val)
{
    if(!(opcode & 0x00002000))
        m_r[(opcode>>19) & 0x1f] = val;
    else {
        trap("I960: %x: set_ri on literal?", m_PIP);
    }
}

void I960Core::set_ri2(uint32_t opcode, uint32_t val, uint32_t val2)
{
    if(!(opcode & 0x00002000))
    {
        m_r[(opcode>>19) & 0x1f] = val;
        m_r[((opcode>>19) & 0x1f)+1] = val2;
    }
    else {
        trap("I960: %x: set_ri2 on literal?", m_PIP);
    }
}

void I960Core::set_ri64(uint32_t opcode, uint64_t val)
{
    if(!(opcode & 0x00002000)) {
        m_r[(opcode>>19) & 0x1f] = val;
        m_r[((opcode>>19) & 0x1f)+1] = val >> 32;
    } else
        trap("I960: %x: set_ri64 on literal?", m_PIP);
}

uint32_t I960Core::get_1_ci(uint32_t opcode)
{
    if(!(opcode & 0x00002000))
        return m_r[(opcode >> 19) & 0x1f];
    else
        return (opcode >> 19) & 0x1f;
}

uint32_t I960Core::get_2_ci(uint32_t opcode)
{
    return m_r[(opcode >> 14) & 0x1f];
}

uint32_t I960Core::get_disp(uint32_t opcode)
{
    return sext(opcode, 24) - 4;
}

uint32_t I960Core::get_disp_s(uint32_t opcode)
{
    return sext(opcode, 13) - 4;
}

void I960Core::cmp_s(int32_t v1, int32_t v2)
{
    m_AC &= ~7;
    if(v1<v2)
        m_AC |= 4;
    else if(v1 == v2)
        m_AC |= 2;
    else
        m_AC |= 1;
}

void I960Core::cmp_u(uint32_t v1, uint32_t v2)
{
    m_AC &= ~7;
    if(v1<v2)
        m_AC |= 4;
    else if(v1 == v2)
        m_AC |= 2;
    else
        m_AC |= 1;
}

void I960Core::concmp_s(int32_t v1, int32_t v2)
{
    m_AC &= ~7;
    if(v1 <= v2)
        m_AC |= 2;
    else
        m_AC |= 1;
}

void I960Core::concmp_u(uint32_t v1, uint32_t v2)
{
    m_AC &= ~7;
    if(v1 <= v2)
        m_AC |= 2;
    else
        m_AC |= 1;
}

void I960Core::bxx(uint32_t opcode, int mask)
{
    if(m_AC & mask) {
        m_IP += get_disp(opcode);
        m_IP &= ~3;
    }
}

void I960Core::fxx(uint32_t opcode, int mask)
{
    if(m_AC & mask) {
        trap("Taking the fault on a FAULT insn not yet supported");
    }
}

void I960Core::bxx_s(uint32_t opcode, int mask)
{
    if(m_AC & mask) {
        m_IP += get_disp_s(opcode);
        m_IP &= ~3;
    }
}

void I960Core::test(uint32_t opcode, int mask)
{
    if(m_AC & mask)
        m_r[(opcode>>19) & 0x1f] = 1;
    else
        m_r[(opcode>>19) & 0x1f] = 0;
}

// interrupt dispatch
void I960Core::take_interrupt(int vector, int lvl)
{
    int int_tab =  m_bus.read_dword(m_PRCB+20);    // interrupt table
    int int_SP  =  m_bus.read_dword(m_PRCB+24);    // interrupt stack
    int SP;
    uint32_t IRQV;

    IRQV = m_bus.read_dword(int_tab + 36 + (vector-8)*4);

    // start the process
    if(!(m_PC & 0x2000))    // if this is a nested interrupt, don't re-get int_SP
    {
        SP = int_SP;
    }
    else
    {
        SP = m_r[I960_SP];
    }

    SP = (SP + 63) & ~63;
    SP += 64;   // add padding to prevent buffer underflow when saving processor state

    do_call(IRQV, 7, SP);

    // save the processor state
    m_bus.write_dword(m_r[I960_FP]-16, m_PC);
    m_bus.write_dword(m_r[I960_FP]-12, m_AC);
    // store the vector
    m_bus.write_dword(m_r[I960_FP]-8, vector-8);

    m_PC &= ~0x001f0401;    // clear priority (bits 16-20), trace-fault pending (bit 10) and trace enable (bit 0)
    m_PC |= (lvl<<16);      // set CPU level to current IRQ level
    m_PC |= 0x2002;         // set supervisor mode & interrupt flag
}

void I960Core::check_immediate_irqs()
{
    // intdis masks delivery without changing the priority field, which is how
    // the Jx firmware runs its critical sections.
    if(m_interrupts_disabled)
        return;

    int cpu_pri = (m_PC >> 16) & 0x1f;

    if ((m_immediate_irq) && ((cpu_pri < m_immediate_pri) || (m_immediate_pri == 31)))
    {
        take_interrupt(m_immediate_vector, m_immediate_pri);
        m_immediate_irq = 0;
    }
}

void I960Core::check_pending_irqs()
{
    if(m_interrupts_disabled)
        return;

    int int_tab = m_bus.read_dword(m_PRCB + 20);    // interrupt table
    int cpu_pri = (m_PC >> 16) & 0x1f;
    int pending_pri = m_bus.read_dword(int_tab);    // read pending priorities
    int take = -1;
    static const uint32_t lvlmask[4] = { 0x000000ff, 0x0000ff00, 0x00ff0000, 0xff000000 };

    for (int lvl = 31; lvl >= 0; lvl--) {
        if ((pending_pri & (1 << lvl)) && ((cpu_pri < lvl) || (lvl == 31))) {
            int word, wordl, wordh;

            // figure out which word contains this level's priorities
            word = ((lvl / 4) * 4) + 4; // (lvl/4) = word address, *4 for byte address, +4 to skip pending priorities
            wordl = (lvl % 4) * 8;
            wordh = (wordl + 8) - 1;

            int vword = m_bus.read_dword(int_tab + word);

            // take the first vector we find for this level
            for (int irq = wordh; irq >= wordl; irq--) {
                if (vword & (1 << irq)) {
                    // clear pending bit
                    vword &= ~(1 << irq);
                    m_bus.write_dword(int_tab + word, vword);
                    take = irq;
                    break;
                }
            }

            // if no vectors were found at our level, it's an error
            if (take == -1) {
                note("i960: ERROR! no vector found for pending level %d", lvl);

                // try to recover...
                pending_pri &= ~(1 << lvl);
                m_bus.write_dword(int_tab, pending_pri);
                return;
            }

            // if no vectors are waiting for this level, clear the level bit
            if (!(vword & lvlmask[lvl % 4])) {
                pending_pri &= ~(1 << lvl);
                m_bus.write_dword(int_tab, pending_pri);
            }

            take += ((lvl / 4) * 32);

            take_interrupt(take, lvl);
            return;
        }
    }
}

void I960Core::do_call(uint32_t adr, int type, uint32_t stack)
{
    int i;
    uint32_t FP;

    // call and callx take 9 cycles base
    m_cycles += 9;

    // set the new RIP
    m_r[I960_RIP] = m_IP;
//  osd_printf_debug("CALL (type %d): FP %x, %x => %x, stack %x, rcache_pos %d\n", type, m_r[I960_FP], m_r[I960_RIP], adr, stack, m_rcache_pos);

    // are we out of cache entries?
    if (m_rcache_pos >= I960_RCACHE_SIZE) {
        // flush the current register set to the current frame
        FP = m_r[I960_FP] & ~0x3f;
        for (i = 0; i < 16; i++) {
            m_bus.write_dword(FP + (i*4), m_r[i]);
        }
    }
    else    // a cache entry is available, use it
    {
        memcpy(&m_rcache[m_rcache_pos][0], m_r, 0x10 * sizeof(uint32_t));
        m_rcache_frame_addr[m_rcache_pos] = m_r[I960_FP] & ~0x3f;
    }
    m_rcache_pos++;

    m_IP = adr;
    m_r[I960_PFP] = m_r[I960_FP] & ~7;
    m_r[I960_PFP] |= type;

    if(type == 7) { // interrupts need special handling
        // set the stack to the passed-in value to properly handle nested interrupts
        // (can't set it externally or the original program's SP will be lost)
        m_r[I960_SP] = stack;
    }

    m_r[I960_FP]  = (m_r[I960_SP] + 63) & ~63;
    m_r[I960_SP]  = m_r[I960_FP] + 64;
}

void I960Core::do_ret_0()
{
//  int type = m_r[I960_PFP] & 7;

    m_r[I960_FP] = m_r[I960_PFP] & ~0x3f;

    m_rcache_pos--;

    // normal situation: if we're still above rcache size, we're not in cache.
    // abnormal situation (after the app does a FLUSHREG): rcache_pos will be 0
    // coming in, but we must still treat it as a not-in-cache situation.
    if ((m_rcache_pos >= I960_RCACHE_SIZE) || (m_rcache_pos < 0))
    {
        int i;
        for(i=0; i<0x10; i++)
            m_r[i] = m_bus.read_dword(m_r[I960_FP]+4*i);

        if (m_rcache_pos < 0)
        {
            m_rcache_pos = 0;
        }
    }
    else
    {
        memcpy(m_r, m_rcache[m_rcache_pos], 0x10*sizeof(uint32_t));
    }

//  osd_printf_debug("RET (type %d): FP %x, %x => %x, rcache_pos %d\n", type, m_r[I960_FP], m_IP, m_r[I960_RIP], m_rcache_pos);
    m_IP = m_r[I960_RIP];
}

void I960Core::do_ret()
{
    uint32_t x, y;
    m_cycles += 7;
    switch(m_r[I960_PFP] & 7) {
    case 0:
        do_ret_0();
        break;

    case 7:
        x = m_bus.read_dword(m_r[I960_FP]-16);
        y = m_bus.read_dword(m_r[I960_FP]-12);
        do_ret_0();
        m_AC = y;
        // #### test supervisor
        m_PC = x;

        // check for another IRQ now that we're back
        check_pending_irqs();
        break;

    default:
        trap("I960: %x: Unsupported return mode %d", m_PIP, m_r[I960_PFP] & 7);
    }
}

// if last opcode was a multi dword burst read opcode save the data here
// i.e. Model 2 FIFO reads with ldl, ldt, ldq
void I960Core::execute_op(uint32_t opcode)
{
    uint32_t t1, t2;

    // The Jx instructions the MAME core does not carry, and the Kx floating
    // point it does, are both handled here so the block below stays as it
    // came from MAME.
    if(opcode >= 0x58000000 && execute_reg_ext(opcode))
        return;

    switch(opcode >> 24) {
        case 0x08: // b
            m_cycles += 1;
            m_IP += get_disp(opcode);
            break;

        case 0x09: // call
            do_call(m_IP+get_disp(opcode), 0, m_r[I960_SP]);
            break;

        case 0x0a: // ret
            do_ret();
            break;

        case 0x0b: // bal
            m_cycles += 5;
            m_r[0x1e] = m_IP;
            m_IP += get_disp(opcode);
            break;

        case 0x10: // bno
            m_cycles += 1;
            if(!(m_AC & 7)) {
                m_IP += get_disp(opcode);
            }
            break;

        case 0x11: // bg
            m_cycles += 1;
            bxx(opcode, 1);
            break;

        case 0x12: // be
            m_cycles += 1;
            bxx(opcode, 2);
            break;

        case 0x13: // bge
            m_cycles += 1;
            bxx(opcode, 3);
            break;

        case 0x14: // bl
            m_cycles += 1;
            bxx(opcode, 4);
            break;

        case 0x15: // bne
            m_cycles += 1;
            bxx(opcode, 5);
            break;

        case 0x16: // ble
            m_cycles += 1;
            bxx(opcode, 6);
            break;

        case 0x17: // bo
            m_cycles += 1;
            bxx(opcode, 7);
            break;

        case 0x18: // faultno
            m_cycles += 1;
            if(!(m_AC & 7)) {
                m_IP += get_disp(opcode);
            }
            break;

        case 0x19: // faultg
            m_cycles += 1;
            fxx(opcode, 1);
            break;

        case 0x1a: // faulte
            m_cycles += 1;
            fxx(opcode, 2);
            break;

        case 0x1b: // faultge
            m_cycles += 1;
            fxx(opcode, 3);
            break;

        case 0x1c: // faultl
            m_cycles += 1;
            fxx(opcode, 4);
            break;

        case 0x1d: // faultne
            m_cycles += 1;
            fxx(opcode, 5);
            break;

        case 0x1e: // faultle
            m_cycles += 1;
            fxx(opcode, 6);
            break;

        case 0x1f: // faulto
            m_cycles += 1;
            fxx(opcode, 7);
            break;

        case 0x20: // testno
            m_cycles += 1;
            if(!(m_AC & 7))
                m_r[(opcode>>19) & 0x1f] = 1;
            else
                m_r[(opcode>>19) & 0x1f] = 0;
            break;

        case 0x21: // testg
            m_cycles += 1;
            test(opcode, 1);
            break;

        case 0x22: // teste
            m_cycles += 1;
            test(opcode, 2);
            break;

        case 0x23: // testge
            m_cycles += 1;
            test(opcode, 3);
            break;

        case 0x24: // testl
            m_cycles += 1;
            test(opcode, 4);
            break;

        case 0x25: // testne
            m_cycles += 1;
            test(opcode, 5);
            break;

        case 0x26: // testle
            m_cycles += 1;
            test(opcode, 6);
            break;

        case 0x27: // testo
            m_cycles += 1;
            test(opcode, 7);
            break;

        case 0x30: // bbc
            m_cycles += 4;
            t1 = get_1_ci(opcode) & 0x1f;
            t2 = get_2_ci(opcode);
            if(!(t2 & (1<<t1))) {
                m_AC = (m_AC & ~7) | 2;
                m_IP += get_disp_s(opcode);
            } else
                m_AC &= ~7;
            break;

        case 0x31: // cmp0bg
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_u(t1, t2);
            bxx_s(opcode, 1);
            break;

        case 0x32: // cmpobe
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_u(t1, t2);
            bxx_s(opcode, 2);
            break;

        case 0x33: // cmpobge
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_u(t1, t2);
            bxx_s(opcode, 3);
            break;

        case 0x34: // cmpobl
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_u(t1, t2);
            bxx_s(opcode, 4);
            break;

        case 0x35: // cmpobne
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_u(t1, t2);
            bxx_s(opcode, 5);
            break;

        case 0x36: // cmpoble
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_u(t1, t2);
            bxx_s(opcode, 6);
            break;

        case 0x37: // bbs
            m_cycles += 4;
            t1 = get_1_ci(opcode) & 0x1f;
            t2 = get_2_ci(opcode);
            if(t2 & (1<<t1)) {
                m_AC = (m_AC & ~7) | 2;
                m_IP += get_disp_s(opcode);
            } else
                m_AC &= ~7;
            break;

        case 0x39: // cmpibg
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_s(t1, t2);
            bxx_s(opcode, 1);
            break;

        case 0x3a: // cmpibe
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_s(t1, t2);
            bxx_s(opcode, 2);
            break;

        case 0x3b: // cmpibge
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_s(t1, t2);
            bxx_s(opcode, 3);
            break;

        case 0x3c: // cmpibl
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_s(t1, t2);
            bxx_s(opcode, 4);
            break;

        case 0x3d: // cmpibne
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_s(t1, t2);
            bxx_s(opcode, 5);
            break;

        case 0x3e: // cmpible
            m_cycles += 4;
            t1 = get_1_ci(opcode);
            t2 = get_2_ci(opcode);
            cmp_s(t1, t2);
            bxx_s(opcode, 6);
            break;

        case 0x58:
            switch((opcode >> 7) & 0xf) {
            case 0x0: // notbit
                m_cycles += 2;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2 ^ (1<<(t1 & 31)));
                break;

            case 0x1: // and
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2 & t1);
                break;

            case 0x2: // andnot
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2 & ~t1);
                break;

            case 0x3: // setbit
                m_cycles += 2;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2 | (1<<(t1 & 31)));
                break;

            case 0x4: // notand
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, (~t2) & t1);
                break;

            case 0x6: // xor
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2 ^ t1);
                break;

            case 0x7: // or
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2 | t1);
                break;

            case 0x8: // nor
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, ((~t2) & (~t1)));
                break;

            case 0x9: // xnor
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, ~(t2 ^ t1));
                break;

            case 0xa: // not
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                set_ri(opcode, ~t1);
                break;

            case 0xb: // ornot
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2 | ~t1);
                break;

            case 0xc: // clrbit
                m_cycles += 2;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2 & ~(1<<(t1 & 31)));
                break;

            case 0xd: // notor
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, (~t2) | t1);
                break;

            case 0xe: // nand
                m_cycles += 2;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, ~t2 | ~t1);
                break;

            case 0xf: // alterbit
                m_cycles += 2;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                if(m_AC & 2)
                    set_ri(opcode, t2 | (1<<(t1 & 31)));
                else
                    set_ri(opcode, t2 & ~(1<<(t1 & 31)));
                break;

            default:
                trap("I960: %x: Unhandled 58.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x59:
            switch((opcode >> 7) & 0xf) {
            case 0x0: // addo
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2+t1);
                break;

            case 0x1: // addi
                // #### overflow
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2+t1);
                break;

            case 0x2: // subo
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2-t1);
                break;

            case 0x3: // subi
                // #### overflow
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2-t1);
                break;

            case 0x8: // shro
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t1 >= 32 ? 0 : t2>>t1);
                break;

            case 0xa: // shrdi
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                if(t1 >= 32)
                    set_ri(opcode, 0);
                else if(((int32_t)t2) < 0) {
                    if(t2 & ((1<<t1)-1))
                        set_ri(opcode, (((int32_t)t2)>>t1)+1);
                    else
                        set_ri(opcode, ((int32_t)t2)>>t1);
                } else
                    set_ri(opcode, t2>>t1);
                break;

            case 0xb: // shri
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                if(t1 >= 32)
                    set_ri(opcode, (int32_t)t2 < 0 ? -1 : 0);
                else
                    set_ri(opcode, ((int32_t)t2)>>t1);
                break;

            case 0xc: // shlo
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t1 >= 32 ? 0 : t2<<t1);
                break;

            case 0xd: // rotate
                m_cycles += 1;
                t1 = get_1_ri(opcode) & 0x1f;
                t2 = get_2_ri(opcode);
                set_ri(opcode, std::rotl(t2, t1));
                break;

            case 0xe: // shli
                // missing overflow
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                // TODO: on later models, sign is always preserved even upon overflow
                set_ri(opcode, t1 >= 32 ? 0 : t2<<t1);
                break;

            default:
                trap("I960: %x: Unhandled 59.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x5a:
            switch((opcode >> 7) & 0xf) {
            case 0x0: // cmpo
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                cmp_u(t1, t2);
                break;

            case 0x1: // cmpi
                m_cycles += 1;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                cmp_s(t1, t2);
                break;

            case 0x2: // concmpo
                m_cycles += 1;
                if(!(m_AC & 0x4)) {
                    t1 = get_1_ri(opcode);
                    t2 = get_2_ri(opcode);
                    concmp_u(t1, t2);
                }
                break;

            case 0x3: // concmpi
                m_cycles += 1;
                if(!(m_AC & 0x4)) {
                    t1 = get_1_ri(opcode);
                    t2 = get_2_ri(opcode);
                    concmp_s(t1, t2);
                }
                break;

            case 0x4: // cmpinco
                m_cycles += 2;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                cmp_u(t1, t2);
                set_ri(opcode, t2+1);
                break;

            case 0x5: // cmpinci
                m_cycles += 2;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                cmp_s(t1, t2);
                set_ri(opcode, t2+1);
                break;

            case 0x6: // cmpdeco
                m_cycles += 2;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                cmp_u(t1, t2);
                set_ri(opcode, t2-1);
                break;

            case 0x7: // cmpdeci
                m_cycles += 2;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                cmp_s(t1, t2);
                set_ri(opcode, t2-1);
                break;

            case 0xc: // scanbyte
                m_cycles += 2;
                m_AC &= ~7;     // clear CC
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                if ((t1 & 0xff000000) == (t2 & 0xff000000) ||
                    (t1 & 0x00ff0000) == (t2 & 0x00ff0000) ||
                    (t1 & 0x0000ff00) == (t2 & 0x0000ff00) ||
                    (t1 & 0x000000ff) == (t2 & 0x000000ff))
                {
                    m_AC |= 2;
                }
                break;

            case 0xe: // chkbit
                m_cycles += 2;
                t1 = get_1_ri(opcode) & 0x1f;
                t2 = get_2_ri(opcode);
                if(t2 & (1<<t1))
                    m_AC = (m_AC & ~7) | 2;
                else
                    m_AC &= ~7;
                break;

            default:
                trap("I960: %x: Unhandled 5a.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x5b:
            switch((opcode >> 7) & 0xf) {
            case 0x0:   // addc
                {
                    uint64_t res;

                    m_cycles += 2;
                    t1 = get_1_ri(opcode);
                    t2 = get_2_ri(opcode);
                    res = t2+(t1+((m_AC>>1)&1));
                    set_ri(opcode, res&0xffffffff);

                    m_AC &= ~0x3;   // clear C and V
                    // set carry
                    m_AC |= ((res) & (((uint64_t)1) << 32)) ? 0x2 : 0;
                    // set overflow
                    m_AC |= (((res) ^ (t1)) & ((res) ^ (t2)) & 0x80000000) ? 1: 0;
                }
                break;

            case 0x2:   // subc
                {
                    uint64_t res;

                    m_cycles += 2;
                    t1 = get_1_ri(opcode);
                    t2 = get_2_ri(opcode);
                    // dst = src2 - src1 - 1 + C, or src2 + ~src1 + C
                    res = (uint64_t)t2 + (uint64_t)(uint32_t)~t1 + ((m_AC>>1)&1);
                    set_ri(opcode, res&0xffffffff);

                    m_AC &= ~0x7;   // cc = 0CV
                    // set carry
                    m_AC |= ((res) & (((uint64_t)1) << 32)) ? 0x2 : 0;
                    // set overflow
                    m_AC |= (((t2) ^ (t1)) & ((t2) ^ (res)) & 0x80000000) ? 1 : 0;
                }
                break;

            default:
                trap("I960: %x: Unhandled 5b.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x5c:
            switch((opcode >> 7) & 0xf) {
            case 0xc: // mov
                m_cycles += 2;
                t1 = get_1_ri(opcode);
                set_ri(opcode, t1);
                break;

            default:
                trap("I960: %x: Unhandled 5c.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x5d:
            switch((opcode >> 7) & 0xf) {
            case 0xc: // movl
                m_cycles += 2;
                t2 = (opcode>>19) & 0x1e;
                if(opcode & 0x00000800) { // litteral
                    t1 = opcode & 0x1f;
                    m_r[t2] = m_r[t2+1] = t1;
                } else
                    memcpy(m_r+t2, m_r+(opcode & 0x1f), 2*sizeof(uint32_t));
                break;

            default:
                trap("I960: %x: Unhandled 5d.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x5e:
            switch((opcode >> 7) & 0xf) {
            case 0xc: // movt
                m_cycles += 3;
                t2 = (opcode>>19) & 0x1c;
                if(opcode & 0x00000800) { // litteral
                    t1 = opcode & 0x1f;
                    m_r[t2] = m_r[t2+1] = m_r[t2+2]= t1;
                } else
                    memcpy(m_r+t2, m_r+(opcode & 0x1f), 3*sizeof(uint32_t));
                break;

            default:
                trap("I960: %x: Unhandled 5e.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x5f:
            switch((opcode >> 7) & 0xf) {
            case 0xc: // movq
                m_cycles += 4;
                t2 = (opcode>>19) & 0x1c;
                if(opcode & 0x00000800) { // litteral
                    t1 = opcode & 0x1f;
                    m_r[t2] = m_r[t2+1] = m_r[t2+2] = m_r[t2+3] = t1;
                } else
                    memcpy(m_r+t2, m_r+(opcode & 0x1f), 4*sizeof(uint32_t));
                break;

            default:
                trap("I960: %x: Unhandled 5f.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x60:
            switch((opcode >> 7) & 0xf) {
            case 0x0: // synmov
                m_cycles += 6;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                // interrupt control register
                if(t1 == 0xff000004)
                    m_ICR = m_bus.read_dword(t2);
                else
                    m_bus.write_dword(t1,    m_bus.read_dword(t2));
                m_AC = (m_AC & ~7) | 2;
                break;

            case 0x2: // synmovq
                m_cycles += 12;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                if(t1 == 0xff000010)
                    send_iac(t2);
                else {
                    m_bus.write_dword(t1,    m_bus.read_dword(t2));
                    m_bus.write_dword(t1+4,  m_bus.read_dword(t2+4));
                    m_bus.write_dword(t1+8,  m_bus.read_dword(t2+8));
                    m_bus.write_dword(t1+12, m_bus.read_dword(t2+12));
                }
                m_AC = (m_AC & ~7) | 2;
                break;

            default:
                trap("I960: %x: Unhandled 60.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x64:
            switch((opcode >> 7) & 0xf) {
            case 0x0: // spanbit
                {
                    uint32_t res = 0xffffffff;
                    int i;

                    m_cycles += 10;

                    t1 = get_1_ri(opcode);
                    m_AC &= ~7;

                    for (i = 31; i >= 0; i--)
                    {
                        if (!(t1 & (1<<i)))
                        {
                            m_AC |= 2;
                            res = i;
                            break;
                        }
                    }

                    set_ri(opcode, res);
                }
                break;

            case 0x1: // scanbit
                {
                    uint32_t res = 0xffffffff;
                    int i;

                    m_cycles += 10;

                    t1 = get_1_ri(opcode);
                    m_AC &= ~7;

                    for (i = 31; i >= 0; i--)
                    {
                        if (t1 & (1<<i))
                        {
                            m_AC |= 2;
                            res = i;
                            break;
                        }
                    }

                    set_ri(opcode, res);
                }
                break;

            case 0x4: // dmovt
                /*
                    The dmovt instruction moves a 32-bit word from one register to another
                    and tests the least-significant byte of the operand to determine if it is a
                    valid ASCII-coded decimal digit (001100002 through 001110012,
                    corresponding to the decimal digits 0 through 9). For valid digits, the
                    condition code (CC) is set to 000; otherwise the condition code is set to
                    010.
                */
                m_cycles += 7;
                t1 = get_1_ri(opcode);
                set_ri(opcode, t1);
                m_AC &= 0xfff8;
                if ((t1 & 0xff) < 0x30 || (t1 & 0xff) > 0x39)
                    m_AC |= 2;
                break;

            case 0x5: // modac
                m_cycles += 10;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, m_AC);
                m_AC = (m_AC & ~t1) | (t2 & t1);
                break;

            default:
                trap("I960: %x: Unhandled 64.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x65:
            switch((opcode >> 7) & 0xf) {
            case 0x5: // modpc
                m_cycles += 10;
                t1 = m_PC;
                t2 = get_2_ri(opcode);
                m_PC = (m_PC & ~t2) | (m_r[(opcode>>19) & 0x1f] & t2);
                set_ri(opcode, t1);
                if ((t1 >> 16 & 0x1f) > (m_PC >> 16 & 0x1f))
                    check_pending_irqs();
                break;

            default:
                trap("I960: %x: Unhandled 65.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x66:
            switch((opcode >> 7) & 0xf) {
            case 0x0: // calls
                t1 = get_1_ri(opcode);
                t2 = m_bus.read_dword(m_SAT + 152);    // get pointer to system procedure table
                t2 = m_bus.read_dword(t2 + 48 + (t1 * 4));
                if ((t2 & 3) != 0)
                {
                    trap("I960: system calls that jump into supervisor mode aren't yet supported");
                }
                do_call(t2, 0, m_r[I960_SP]);
                break;

            case 0xd: // flushreg
                if (m_rcache_pos > 4)
                {
                    m_rcache_pos = 4;
                }
                for(t1=0; int32_t(t1) < m_rcache_pos; t1++)
                {
                    int i;

                    for (i = 0; i < 0x10; i++)
                    {
                        m_bus.write_dword(m_rcache_frame_addr[t1] + (i * sizeof(uint32_t)), m_rcache[t1][i]);
                    }
                }
                m_rcache_pos = 0;
                break;

            default:
                trap("I960: %x: Unhandled 66.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x67:
            switch((opcode >> 7) & 0xf) {
            case 0x0: // emul
                m_cycles += 37;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);

                set_ri64(opcode, (uint64_t(t1) * uint64_t(t2)));
                break;

            case 0x1: // ediv
                m_cycles += 37;
                {
                    uint64_t src1, src2;

                    src1 = get_1_ri(opcode);
                    src2 = get_2_ri64(opcode);

                    set_ri2(opcode, src2 % src1, src2 / src1);
                }
                break;


            default:
                trap("I960: %x: Unhandled 67.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x70:
            switch((opcode >> 7) & 0xf) {
            case 0x1: // mulo
                m_cycles += 18;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2*t1);
                break;

            case 0x8: // remo
                m_cycles += 37;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, t2%t1);
                break;

            case 0xb: // divo
                m_cycles += 37;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                if (t1 == 0)    // HACK!
                    set_ri(opcode, 0);
                else
                    set_ri(opcode, t2/t1);
                break;

            default:
                trap("I960: %x: Unhandled 70.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x74:
            switch((opcode >> 7) & 0xf) {
            case 0x1: // muli
                m_cycles += 18;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, ((int32_t)t2)*((int32_t)t1));
                break;

            case 0x8: // remi
                m_cycles += 37;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, ((int32_t)t2)%((int32_t)t1));
                break;

            case 0x9:{// modi
                int32_t src1, src2, dst;
                m_cycles += 37;
                src1 = (int32_t)get_1_ri(opcode);
                src2 = (int32_t)get_2_ri(opcode);
                dst = src2 - ((src2/src1)*src1);
                if(((src1 ^ src2) < 0) && (dst != 0))   // operands of opposite sign (the product would overflow)
                    dst += src1;
                set_ri(opcode, dst);
                break;
            }

            case 0xb: // divi
                m_cycles += 37;
                t1 = get_1_ri(opcode);
                t2 = get_2_ri(opcode);
                set_ri(opcode, ((int32_t)t2)/((int32_t)t1));
                break;

            default:
                trap("I960: %x: Unhandled 74.%x", m_PIP, (opcode >> 7) & 0xf);
            }
            break;

        case 0x80: { // ldob
            m_cycles += 4;
            uint8_t v = m_bus.read_byte(get_ea(opcode));
                m_r[(opcode>>19)&0x1f] = v;
            break;
        }

        case 0x82: // stob
            m_cycles += 2;
            m_bus.write_byte(get_ea(opcode), m_r[(opcode>>19)&0x1f]);
            break;

        case 0x84: // bx
            m_cycles += 3;
            m_IP = get_ea(opcode);
            break;

        case 0x85: // balx
            m_cycles += 5;
            t1 = get_ea(opcode);
            m_r[(opcode>>19)&0x1f] = m_IP;
            m_IP = t1;
            break;

        case 0x86: // callx
            t1 = get_ea(opcode);
            do_call(t1, 0, m_r[I960_SP]);
            break;

        case 0x88: { // ldos
            m_cycles += 4;
            uint16_t v = read_word_unaligned(get_ea(opcode));
                m_r[(opcode>>19)&0x1f] = v;
            break;
        }

        case 0x8a: // stos
            m_cycles += 2;
            write_word_unaligned(get_ea(opcode), m_r[(opcode>>19)&0x1f]);
            break;

        case 0x8c: // lda
            m_cycles += 1;
            m_r[(opcode>>19)&0x1f] = get_ea(opcode);
            break;

        case 0x90: { // ld
            m_cycles += 4;
            uint32_t v = read_dword_unaligned(get_ea(opcode));
                m_r[(opcode>>19)&0x1f] = v;
            break;
        }

        case 0x92: // st
            m_cycles += 2;
            write_dword_unaligned(get_ea(opcode), m_r[(opcode>>19)&0x1f]);
            break;

        case 0x98:{// ldl
            int i;
            m_cycles += 5;
            t1 = get_ea(opcode);
            t2 = (opcode>>19)&0x1e;
            for(i=0; i<2; i++) {
                m_r[t2+i] = read_dword_unaligned(t1);
                t1 += 4;
            }
            break;
        }

        case 0x9a:{// stl
            int i;
            m_cycles += 3;
            t1 = get_ea(opcode);
            t2 = (opcode>>19)&0x1e;
            for(i=0; i<2; i++) {
                write_dword_unaligned(t1, m_r[t2+i]);
                t1 += 4;
            }
            break;
        }

        case 0xa0:{// ldt
            int i;
            m_cycles += 6;
            t1 = get_ea(opcode);
            t2 = (opcode>>19)&0x1c;
            for(i=0; i<3; i++) {
                m_r[t2+i] = read_dword_unaligned(t1);
                t1 += 4;
            }
            break;
        }

        case 0xa2:{// stt
            int i;
            m_cycles += 4;
            t1 = get_ea(opcode);
            t2 = (opcode>>19)&0x1c;
            for(i=0; i<3; i++) {
                write_dword_unaligned(t1, m_r[t2+i]);
                t1 += 4;
            }
            break;
        }

        case 0xb0:{// ldq
            int i;
            m_cycles += 7;
            t1 = get_ea(opcode);
            t2 = (opcode>>19)&0x1c;
            for(i=0; i<4; i++) {
                m_r[t2+i] = read_dword_unaligned(t1);
                t1 += 4;
            }
            break;
        }

        case 0xb2:{// stq
            int i;
            m_cycles += 5;
            t1 = get_ea(opcode);
            t2 = (opcode>>19)&0x1c;
            for(i=0; i<4; i++) {
                write_dword_unaligned(t1, m_r[t2+i]);
                t1 += 4;
            }
            break;
        }

        case 0xc0: { // ldib
            m_cycles += 4;
            int8_t v = m_bus.read_byte(get_ea(opcode));
                m_r[(opcode>>19)&0x1f] = v;
            break;
        }

        case 0xc2: // stib
            m_cycles += 2;
            m_bus.write_byte(get_ea(opcode), m_r[(opcode>>19)&0x1f]);
            break;

        case 0xc8: { // ldis
            m_cycles += 4;
            int16_t v = read_word_unaligned(get_ea(opcode));
                m_r[(opcode>>19)&0x1f] = v;
            break;
        }

        case 0xca: // stis
            m_cycles += 2;
            write_word_unaligned(get_ea(opcode), m_r[(opcode>>19)&0x1f]);
            break;

        default:
            trap("I960: %x: Unhandled %02x", m_PIP, opcode >> 24);
    }

}

// ---------------------------------------------------------------------------
// The Jx additions.
//
// The conditional arithmetic and select family is a regular block at 0x78x
// through 0x7fx: the middle nibble is the condition code, the low nibble
// picks addo/addi/subo/subi/sel. The firmware uses it constantly - over 1100
// sites - so it is not optional the way the Kx floating point is.
// ---------------------------------------------------------------------------

namespace {
bool condition_holds(uint32_t ac, int cc)
{
    // The "no" condition is the odd one out: it asks for no bits set rather
    // than for a bit in common.
    return cc == CC_NO ? (ac & 7) == 0 : ((ac & 7) & cc) != 0;
}
}

void I960Core::cond_add(uint32_t opcode, int mask, bool is_signed)
{
    (void)is_signed;    // integer overflow faults are not modelled, as in MAME
    const uint32_t t1 = get_1_ri(opcode), t2 = get_2_ri(opcode);
    if(condition_holds(m_AC, mask))
        set_ri(opcode, t2 + t1);
}

void I960Core::cond_sub(uint32_t opcode, int mask, bool is_signed)
{
    (void)is_signed;
    const uint32_t t1 = get_1_ri(opcode), t2 = get_2_ri(opcode);
    if(condition_holds(m_AC, mask))
        set_ri(opcode, t2 - t1);
}

void I960Core::cond_sel(uint32_t opcode, int mask)
{
    // sel takes both operands either way: src2 when the condition holds,
    // src1 when it does not.
    const uint32_t t1 = get_1_ri(opcode), t2 = get_2_ri(opcode);
    set_ri(opcode, condition_holds(m_AC, mask) ? t2 : t1);
}

bool I960Core::execute_reg_ext(uint32_t opcode)
{
    // The 12-bit REG opcode, assembled the way binutils does it.
    const uint32_t reg = ((opcode >> 20) & 0xff0) | ((opcode >> 7) & 0xf);
    uint32_t t1, t2;

    // The conditional block first, since it is regular.
    if(reg >= 0x780 && reg <= 0x7f4) {
        const int cc = (reg >> 4) & 7;
        switch(reg & 0xf) {
        case 0x0: m_cycles += 1; cond_add(opcode, cc, false); return true;   // addo<cc>
        case 0x1: m_cycles += 1; cond_add(opcode, cc, true);  return true;   // addi<cc>
        case 0x2: m_cycles += 1; cond_sub(opcode, cc, false); return true;   // subo<cc>
        case 0x3: m_cycles += 1; cond_sub(opcode, cc, true);  return true;   // subi<cc>
        case 0x4: m_cycles += 1; cond_sel(opcode, cc);        return true;   // sel<cc>
        default: break;     // the rest of this range is Kx floating point
        }
    }

    switch(reg) {
    // -- compares on byte and short operands, which the MAME core lacks -----
    case 0x594:  // cmpob
        m_cycles += 1;
        cmp_u(get_1_ri(opcode) & 0xff, get_2_ri(opcode) & 0xff);
        return true;

    case 0x595:  // cmpib
        m_cycles += 1;
        cmp_s(int8_t(get_1_ri(opcode)), int8_t(get_2_ri(opcode)));
        return true;

    case 0x596:  // cmpos
        m_cycles += 1;
        cmp_u(get_1_ri(opcode) & 0xffff, get_2_ri(opcode) & 0xffff);
        return true;

    case 0x597:  // cmpis
        m_cycles += 1;
        cmp_s(int16_t(get_1_ri(opcode)), int16_t(get_2_ri(opcode)));
        return true;

    case 0x5ad:  // bswap
        m_cycles += 1;
        set_ri(opcode, __builtin_bswap32(get_1_ri(opcode)));
        return true;

    // -- interrupt enable state --------------------------------------------
    // These are the Jx way of doing what the Kx did with the PC register's
    // priority field. The core tracks the flag and check_pending_irqs()
    // honours it; nothing else about them is observable.
    case 0x5b4:  // intdis
        m_cycles += 1;
        m_interrupts_disabled = true;
        return true;

    case 0x5b5:  // inten
        m_cycles += 1;
        m_interrupts_disabled = false;
        check_pending_irqs();
        return true;

    case 0x5d8:  // eshro
        m_cycles += 1;
        {
            const uint64_t wide = get_2_ri64(opcode);
            set_ri(opcode, uint32_t(wide >> (get_1_ri(opcode) & 0x1f)));
        }
        return true;

    // -- atomic read-modify-write ------------------------------------------
    // No other bus master is modelled, so these are atomic by construction.
    case 0x610:  // atmod
        m_cycles += 1;
        {
            const uint32_t address = get_1_ri(opcode) & ~3;
            const uint32_t mask = get_2_ri(opcode);
            const int dst = (opcode >> 19) & 0x1f;
            t1 = m_bus.read_dword(address);
            m_bus.write_dword(address, (m_r[dst] & mask) | (t1 & ~mask));
            m_r[dst] = t1;
        }
        return true;

    case 0x612:  // atadd
        m_cycles += 1;
        {
            const uint32_t address = get_1_ri(opcode) & ~3;
            t1 = m_bus.read_dword(address);
            m_bus.write_dword(address, t1 + get_2_ri(opcode));
            set_ri(opcode, t1);
        }
        return true;

    // -- bit field and trace controls --------------------------------------
    case 0x650:  // modify: dst = (src2 & mask) | (dst & ~mask)
        m_cycles += 1;
        {
            const uint32_t mask = get_1_ri(opcode);
            const int dst = (opcode >> 19) & 0x1f;
            m_r[dst] = (get_2_ri(opcode) & mask) | (m_r[dst] & ~mask);
        }
        return true;

    case 0x651:  // extract
        m_cycles += 1;
        {
            const uint32_t bitpos = get_1_ri(opcode), len = get_2_ri(opcode);
            const int dst = (opcode >> 19) & 0x1f;
            const uint32_t shifted = bitpos >= 32 ? 0 : m_r[dst] >> bitpos;
            m_r[dst] = len >= 32 ? shifted : shifted & ((1u << len) - 1);
        }
        return true;

    case 0x654:  // modtc
        m_cycles += 1;
        {
            const uint32_t mask = get_1_ri(opcode);
            t1 = m_TC;
            m_TC = (get_2_ri(opcode) & mask) | (m_TC & ~mask);
            set_ri(opcode, t1);
        }
        return true;

    // -- on-chip control ---------------------------------------------------
    // The Jx interrupt controller and caches are board state, not CPU state,
    // so these are reported to the harness rather than invented here. The
    // firmware's own view of them is what the emulation has to get right, and
    // that is not yet established.
    case 0x658:  // intctl: enable/disable, returning the previous state
        m_cycles += 1;
        t1 = get_1_ri(opcode);
        t2 = m_interrupts_disabled ? 0 : 1;
        if(t1 == 0)
            m_interrupts_disabled = true;
        else if(t1 == 1)
            m_interrupts_disabled = false;
        set_ri(opcode, t2);
        if(on_control) on_control("intctl", t1, t2, 0);
        // Re-enabling delivers what was held off, as inten does.
        if(t1 == 1 && !t2)
            check_pending_irqs();
        return true;

    case 0x659:  // sysctl
        m_cycles += 1;
        t1 = get_1_ri(opcode);
        t2 = get_2_ri(opcode);
        if(on_control) on_control("sysctl", t1, t2, m_r[(opcode >> 19) & 0x1f]);
        else note("I960: %x: sysctl %08x %08x (ignored)", m_PIP, t1, t2);
        return true;

    case 0x65b:  // icctl
    case 0x65c:  // dcctl
        m_cycles += 1;
        t1 = get_1_ri(opcode);
        t2 = get_2_ri(opcode);
        // Neither cache is modelled, so the flush and invalidate operations
        // are genuinely no-ops. The status queries are not, and the harness
        // gets told so it can answer them if the firmware starts asking.
        if(on_control) on_control(reg == 0x65b ? "icctl" : "dcctl", t1, t2, 0);
        set_ri(opcode, 0);
        return true;

    case 0x65d:  // halt
        m_cycles += 1;
        m_stop = true;
        m_stop_reason = I960Stop::Halt;
        return true;

    // -- trace and pipeline ------------------------------------------------
    case 0x66b:  // mark
    case 0x66c:  // fmark
        // A breakpoint trace fault, which only fires with tracing enabled in
        // TC and the PC trace-enable bit set. Neither is modelled, so these
        // are no-ops until something needs them.
        m_cycles += 1;
        return true;

    case 0x66f:  // syncf
        // There is no pipeline to drain and no imprecise fault to wait for.
        m_cycles += 1;
        return true;

    default:
        break;
    }

    // Everything left in the floating-point ranges is Kx-only. The i960JD has
    // no FPU, so reaching one of these means either the firmware is not what
    // we think it is or execution has wandered into data.
    const bool is_fp =
        (reg >= 0x674 && reg <= 0x677) || (reg >= 0x680 && reg <= 0x69f) ||
        (reg >= 0x6c0 && reg <= 0x6e3) ||
        ((reg >= 0x780 && reg <= 0x7f4) && (reg & 0xf) >= 0xb);
    if(is_fp) {
        trap("I960: %x: floating point opcode %03x on a part with no FPU", m_PIP, reg);
        return true;
    }

    return false;
}

// ---------------------------------------------------------------------------
// Reset, run and interrupts.
// ---------------------------------------------------------------------------

void I960Core::reset_at(uint32_t ip, uint32_t sat, uint32_t prcb)
{
    m_SAT = sat;
    m_PRCB = prcb;
    m_IP = ip;
    m_PIP = ip;
    m_PC = 0x001f2002;
    m_AC = 0;
    m_TC = 0;
    m_ICR = 0xff000000;
    m_interrupts_disabled = false;
    m_immediate_irq = 0;
    m_instructions = 0;
    m_cycles = 0;
    m_stop = false;
    m_trap_message.clear();

    std::memset(m_r, 0, sizeof(m_r));
    std::memset(m_rcache, 0, sizeof(m_rcache));
    m_rcache_pos = 0;

    if(prcb) {
        m_r[I960_FP] = m_bus.read_dword(m_PRCB + 24);
        m_r[I960_SP] = m_r[I960_FP] + 64;
    }
}

void I960Core::reset_from_imi()
{
    // The cold-boot path: the initial memory image at address 0 carries the
    // system address table, the PRCB and the first instruction pointer. The
    // MICA Portware does not boot this way - it is downloaded and entered -
    // but a board with a boot ROM in low memory would.
    reset_at(m_bus.read_dword(12), m_bus.read_dword(0), m_bus.read_dword(4));
}

void I960Core::snapshot(Snapshot &out) const
{
    std::memset(&out, 0, sizeof(out));
    std::memcpy(out.r, m_r, sizeof(m_r));
    std::memcpy(out.rcache, m_rcache, sizeof(m_rcache));
    std::memcpy(out.rcache_frame_addr, m_rcache_frame_addr, sizeof(m_rcache_frame_addr));
    out.rcache_pos = m_rcache_pos;
    out.SAT = m_SAT; out.PRCB = m_PRCB; out.PC = m_PC; out.AC = m_AC;
    out.IP = m_IP; out.PIP = m_PIP; out.ICR = m_ICR; out.TC = m_TC;
    out.interrupts_disabled = m_interrupts_disabled;
    out.immediate_irq = m_immediate_irq;
    out.immediate_vector = m_immediate_vector;
    out.immediate_pri = m_immediate_pri;
    std::memcpy(out.irq_line_state, m_irq_line_state, sizeof(m_irq_line_state));
}

uint64_t I960Core::idle_arrival(uint64_t budget)
{
    Snapshot now;
    snapshot(now);
    // Asked every arrival, so the harness's record always spans one pass.
    const bool quiet = idle_quiet();
    if(m_idle_valid && quiet && std::memcmp(&now, &m_idle_state, sizeof(now)) == 0) {
        const uint64_t period = m_instructions - m_idle_instructions;
        const uint64_t passes = period ? budget / period : 0;
        if(passes) {
            const uint64_t cycles = m_cycles - m_idle_cycles;
            m_instructions += passes * period;
            m_cycles += passes * cycles;
            m_idle_skipped += passes * period;
            // The state is unchanged, so the record stays valid; move its
            // counters on so the next arrival measures one pass again.
            m_idle_instructions = m_instructions;
            m_idle_cycles = m_cycles;
            return passes * period;
        }
    }
    m_idle_state = now;
    m_idle_valid = true;
    m_idle_instructions = m_instructions;
    m_idle_cycles = m_cycles;
    return 0;
}

I960Stop I960Core::run(uint64_t steps, uint64_t *executed)
{
    uint64_t done = 0;
    m_stop = false;
    m_stop_reason = I960Stop::Steps;

    check_immediate_irqs();
    m_idle_valid = false;

    while(done < steps && !m_stop) {
        if(m_IP == idle_ip && idle_quiet) {
            done += idle_arrival(steps - done);
            if(done >= steps)
                break;
        }
        m_PIP = m_IP;

        const uint32_t opcode = m_bus.read_dword(m_IP);
        if(on_instruction && !on_instruction(m_IP, opcode)) {
            m_stop_reason = I960Stop::Breakpoint;
            break;
        }

        m_IP += 4;
        execute_op(opcode);

        ++done;
        ++m_instructions;
    }

    if(executed)
        *executed = done;
    return m_stop_reason;
}

void I960Core::set_irq_line(int line, bool asserted)
{
    const int state = asserted ? 1 : 0;
    if(m_irq_line_state[line] == state)
        return;
    m_irq_line_state[line] = state;

    int vector = 0;

    // As in the MAME core, only the four external lines in "normal" (vectored)
    // mode are supported; the i960's IAC-mode interrupt delivery is not.
    switch(line) {
    case I960_IRQ0: vector = m_ICR & 0xff; break;
    case I960_IRQ1: vector = (m_ICR >> 8) & 0xff; break;
    case I960_IRQ2: vector = (m_ICR >> 16) & 0xff; break;
    case I960_IRQ3: vector = (m_ICR >> 24) & 0xff; break;
    }

    if(!vector) {
        note("i960: interrupt line %d is in IAC mode, which is not supported", line);
        return;
    }

    if(state)
        request_interrupt(vector);
}

void I960Core::request_interrupt(int vector)
{
    const uint32_t int_tab = m_bus.read_dword(m_PRCB + 20);
    const int cpu_pri = (m_PC >> 16) & 0x1f;
    const int priority = vector / 8;

    if(((cpu_pri < priority) || (priority == 31)) && m_immediate_irq == 0) {
        m_immediate_irq = 1;
        m_immediate_vector = vector;
        m_immediate_pri = priority;
        return;
    }

    // Otherwise queue it in the pending-interrupt bitfields of the table.
    uint32_t pend = m_bus.read_dword(int_tab);
    pend |= (1 << priority);
    m_bus.write_dword(int_tab, pend);

    const uint32_t word = ((vector / 32) * 4) + 4;
    const uint32_t wordofs = vector % 32;
    pend = m_bus.read_dword(int_tab + word);
    pend |= (1 << wordofs);
    m_bus.write_dword(int_tab + word, pend);
}

}  // namespace mica
