// SPDX-License-Identifier: BSD-3-Clause
// C entry points for the i960 core, so the Python harness can drive it the
// way tools/mica_dsp_boot.py drives the C53.
//
// The bus here is deliberately thin. RAM and the Portware image are plain
// storage held natively, because the core touches them millions of times and
// a callback per access would make a boot run take all day. Everything else -
// the Cisco ASIC, the DSP apertures, anything not backed by storage - falls
// through to a callback, which is where the board model belongs. Unmapped
// addresses with no callback installed stop the run rather than reading as
// zero: a wild access is a finding, not a value.
#include "i960_core.h"

#include <cstring>
#include <memory>
#include <string>
#include <vector>

using mica::I960Bus;
using mica::I960Core;
using mica::I960Stop;

namespace {

typedef uint32_t (*device_read_fn)(void *user, uint32_t address, int size);
typedef void (*device_write_fn)(void *user, uint32_t address, int size, uint32_t data);

struct Region {
    uint32_t base = 0;
    std::vector<uint8_t> storage;
    bool writable = true;

    bool contains(uint32_t address) const
    {
        return address >= base && address - base < storage.size();
    }
};

class HarnessBus : public I960Bus {
public:
    std::vector<Region> regions;
    device_read_fn device_read = nullptr;
    device_write_fn device_write = nullptr;
    void *device_user = nullptr;
    // Set when an access finds neither storage nor a device.
    bool faulted = false;
    uint32_t fault_address = 0;
    bool fault_was_write = false;

    uint8_t *resolve(uint32_t address, uint32_t size, bool for_write)
    {
        for(Region &region : regions) {
            if(!region.contains(address))
                continue;
            if(address - region.base + size > region.storage.size())
                break;      // an access straddling the end of a region
            if(for_write && !region.writable)
                return nullptr;
            return region.storage.data() + (address - region.base);
        }
        return nullptr;
    }

    uint32_t read(uint32_t address, int size)
    {
        if(const uint8_t *p = resolve(address, size, false)) {
            uint32_t value = 0;
            std::memcpy(&value, p, size);       // hosts running this are little-endian
            return value;
        }
        if(device_read)
            return device_read(device_user, address, size);
        faulted = true;
        fault_address = address;
        fault_was_write = false;
        return 0;
    }

    void write(uint32_t address, int size, uint32_t data)
    {
        if(uint8_t *p = resolve(address, size, true)) {
            std::memcpy(p, &data, size);
            return;
        }
        if(device_write) {
            device_write(device_user, address, size, data);
            return;
        }
        faulted = true;
        fault_address = address;
        fault_was_write = true;
    }

    uint8_t read_byte(uint32_t a) override { return uint8_t(read(a, 1)); }
    uint16_t read_word(uint32_t a) override { return uint16_t(read(a, 2)); }
    uint32_t read_dword(uint32_t a) override { return read(a, 4); }
    void write_byte(uint32_t a, uint8_t d) override { write(a, 1, d); }
    void write_word(uint32_t a, uint16_t d) override { write(a, 2, d); }
    void write_dword(uint32_t a, uint32_t d) override { write(a, 4, d); }
};

struct Machine {
    HarnessBus bus;
    I960Core cpu{bus};
    std::string last_error;
    std::vector<uint32_t> breakpoints;
    // Which instruction addresses have been executed, if coverage is on.
    std::vector<uint8_t> coverage;
    uint32_t coverage_base = 0;

    Machine()
    {
        cpu.on_instruction = [this](uint32_t ip, uint32_t) {
            if(!coverage.empty() && ip >= coverage_base &&
               ip - coverage_base < coverage.size())
                coverage[ip - coverage_base] = 1;
            for(uint32_t address : breakpoints)
                if(address == ip)
                    return false;
            return true;
        };
    }
};

void copy_error(char *buffer, size_t size, const std::string &message)
{
    if(!buffer || !size) return;
    std::strncpy(buffer, message.c_str(), size - 1);
    buffer[size - 1] = '\0';
}

}  // namespace

extern "C" {

void *mica_i960_create() { return new (std::nothrow) Machine(); }
void mica_i960_destroy(void *handle) { delete static_cast<Machine *>(handle); }

// Add a span of storage. `writable` distinguishes RAM from the Portware image,
// so a firmware bug that writes over its own code is visible rather than silent.
int mica_i960_map(void *handle, uint32_t base, const uint8_t *bytes, size_t size,
                  int writable, char *error, size_t error_size)
{
    Machine *machine = static_cast<Machine *>(handle);
    if(!machine || !size) {
        copy_error(error, error_size, "invalid i960 region");
        return -1;
    }
    Region region;
    region.base = base;
    region.writable = writable != 0;
    region.storage.assign(size, 0);
    if(bytes)
        std::memcpy(region.storage.data(), bytes, size);
    machine->bus.regions.push_back(std::move(region));
    return 0;
}

void mica_i960_set_device_callbacks(void *handle, device_read_fn read_fn,
                                    device_write_fn write_fn, void *user)
{
    Machine *machine = static_cast<Machine *>(handle);
    if(!machine) return;
    machine->bus.device_read = read_fn;
    machine->bus.device_write = write_fn;
    machine->bus.device_user = user;
}

void mica_i960_reset_at(void *handle, uint32_t ip, uint32_t sat, uint32_t prcb)
{
    if(handle) static_cast<Machine *>(handle)->cpu.reset_at(ip, sat, prcb);
}

void mica_i960_reset_from_imi(void *handle)
{
    if(handle) static_cast<Machine *>(handle)->cpu.reset_from_imi();
}

void mica_i960_add_breakpoint(void *handle, uint32_t address)
{
    if(handle) static_cast<Machine *>(handle)->breakpoints.push_back(address);
}

void mica_i960_clear_breakpoints(void *handle)
{
    if(handle) static_cast<Machine *>(handle)->breakpoints.clear();
}

// Record which instruction addresses execute, over [base, base+size).
void mica_i960_enable_coverage(void *handle, uint32_t base, size_t size)
{
    Machine *machine = static_cast<Machine *>(handle);
    if(!machine) return;
    machine->coverage_base = base;
    machine->coverage.assign(size, 0);
}

size_t mica_i960_read_coverage(void *handle, uint8_t *out, size_t size)
{
    Machine *machine = static_cast<Machine *>(handle);
    if(!machine || !out) return 0;
    const size_t count = std::min(size, machine->coverage.size());
    std::memcpy(out, machine->coverage.data(), count);
    return count;
}

// Returns the stop reason: 0 steps exhausted, 1 trap, 2 halt, 3 breakpoint,
// 4 an access to an address with neither storage nor a device behind it.
int mica_i960_run(void *handle, uint64_t steps, uint64_t *executed)
{
    Machine *machine = static_cast<Machine *>(handle);
    if(!machine) return 1;

    machine->bus.faulted = false;
    const I960Stop stop = machine->cpu.run(steps, executed);

    if(machine->bus.faulted) {
        char message[128];
        std::snprintf(message, sizeof(message), "unmapped %s at %08x",
                      machine->bus.fault_was_write ? "write" : "read",
                      machine->bus.fault_address);
        machine->last_error = message;
        return 4;
    }
    switch(stop) {
    case I960Stop::Trap:
        machine->last_error = machine->cpu.trap_message();
        return 1;
    case I960Stop::Halt: return 2;
    case I960Stop::Breakpoint: return 3;
    default: return 0;
    }
}

uint32_t mica_i960_get_ip(void *handle) { return static_cast<Machine *>(handle)->cpu.ip(); }
void mica_i960_set_ip(void *handle, uint32_t ip) { static_cast<Machine *>(handle)->cpu.set_ip(ip); }
uint32_t mica_i960_get_reg(void *handle, int index) { return static_cast<Machine *>(handle)->cpu.reg(index); }
void mica_i960_set_reg(void *handle, int index, uint32_t v) { static_cast<Machine *>(handle)->cpu.set_reg(index, v); }
uint32_t mica_i960_get_ac(void *handle) { return static_cast<Machine *>(handle)->cpu.ac(); }
uint32_t mica_i960_get_pc(void *handle) { return static_cast<Machine *>(handle)->cpu.pc(); }
uint64_t mica_i960_get_instructions(void *handle) { return static_cast<Machine *>(handle)->cpu.instructions(); }
uint64_t mica_i960_get_cycles(void *handle) { return static_cast<Machine *>(handle)->cpu.cycles(); }
uint32_t mica_i960_get_trap_address(void *handle) { return static_cast<Machine *>(handle)->cpu.trap_address(); }
uint32_t mica_i960_get_trap_opcode(void *handle) { return static_cast<Machine *>(handle)->cpu.trap_opcode(); }

void mica_i960_set_irq_line(void *handle, int line, int asserted)
{
    if(handle) static_cast<Machine *>(handle)->cpu.set_irq_line(line, asserted != 0);
}

void mica_i960_last_error(void *handle, char *error, size_t error_size)
{
    Machine *machine = static_cast<Machine *>(handle);
    copy_error(error, error_size, machine ? machine->last_error : std::string());
}

// Bus access from outside the CPU, for loading and inspection. These go
// through the same path the core uses, so a device callback sees them too.
uint32_t mica_i960_read(void *handle, uint32_t address, int size)
{
    return static_cast<Machine *>(handle)->bus.read(address, size);
}

void mica_i960_write(void *handle, uint32_t address, int size, uint32_t data)
{
    static_cast<Machine *>(handle)->bus.write(address, size, data);
}

}  // extern "C"
