#!/usr/bin/env python3
"""Boot the MICA Portware in the ported i960 core.

The default entry is 0xFEF2CF30, which is the Portware's own entry point: it
is the pointer stored at 0xFEFFFF40, and it is the only code in the image that
sets up sp and fp from constants rather than inheriting them.  From there the
firmware clears its interrupt controller, tests the 0x63840 bytes of task
memory, brings up all three C53s through the ASIC, programs its two timers and
enters its scheduler loop.

The Portware is not a ROM image: IOS downloads it and the board boot ROM
enters it, and 0xFEFFFF00 in the map is ordinary data rather than an i960
Initialization Boot Record - so there is no cold-boot path to follow, and the
image region is RAM, which the firmware's own memory test proves by writing
over part of it.

The ASIC and the i960's on-chip peripherals are modelled in mica_asic.py and
mica_i960_jx.py.  Anything neither of them claims is logged rather than
answered, because an unexplained access is the next thing worth reading.
"""

from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mica_asic import Asic  # noqa: E402
from mica_host import Host, channel_struct  # noqa: E402
from mica_i960_jx import JxPeripherals  # noqa: E402
from mica_i960 import I960, STOP_NAMES  # noqa: E402

# The reconstructed map covers 0xF00000..0x1000000 of a space based here; the
# disassembly is adjusted to 0xF00000, so its addresses are these minus the
# base.  Pointers inside the image - 0xFEF2CF30 at 0xFEFFFF40, for one - carry
# the full form and are what fixes the base.
PORTWARE_BASE = 0xFEF00000

# The scheduler at 0xFEF2D0C4 sweeps twelve task blocks of 0x84B0 bytes from
# here, and the memory test at 0xFEF2CFC4 covers exactly the same 0x63840
# bytes. Each block carries the datapump mailbox pointers this handoff
# identified statically: 0x3C0 transmit, 0x3C4 receive.
TASK_BASE, TASK_STRIDE, TASK_COUNT = 0xFEF5D390, 0x84B0, 12
TASK_TX, TASK_RX = 0x3C0, 0x3C4
# The null task handler, which every block starts out pointing at.
NULL_TASK = 0xFEF2CF10

# The i960's own data RAM and the board SRAM, neither of which is in the map.
# Sized generously: a wrong guess shows up as an unmapped access, and that is
# more useful than a silent zero.
LOW_RAM = (0x00000000, 0x00010000)
BOARD_RAM = (0xFE000000, 0x00400000)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--map", type=Path, default=Path("mica-portware-map.bin"),
        help="the reconstructed Portware address space",
    )
    parser.add_argument(
        "--base", type=lambda v: int(v, 0), default=PORTWARE_BASE,
        help="address the map is loaded at",
    )
    parser.add_argument(
        "--entry", type=lambda v: int(v, 0), default=0xFEF2CF30,
        help="where to start; the default is the Portware entry point",
    )
    parser.add_argument("--steps", type=int, default=400_000_000)
    parser.add_argument("--chunk", type=int, default=100_000)
    parser.add_argument(
        "--stack", type=lambda v: int(v, 0), default=0xFE100000,
        help="frame pointer to start with, in board RAM",
    )
    parser.add_argument(
        "--host", action="store_true",
        help="act as the host once the module is idle: start all six channels "
             "and report what they do",
    )
    parser.add_argument(
        "--read-only-portware", action="store_true",
        help="trap writes into the image instead of letting them land; the "
             "image region is really RAM, so this is a diagnostic, not the "
             "board",
    )
    args = parser.parse_args()

    image = args.map.read_bytes()
    device_reads: Counter[int] = Counter()
    device_writes: list[tuple[int, int, int]] = []

    with I960() as cpu:
        cpu.map(args.base, image, writable=not args.read_only_portware)
        cpu.map(*LOW_RAM)
        cpu.map(*BOARD_RAM)

        asic = Asic()
        jx = JxPeripherals()

        def device_read(address: int, size: int) -> int:
            if asic.covers(address):
                return asic.read(address, size)
            if jx.covers(address):
                return jx.read(address, size)
            device_reads[address] += 1
            return 0

        def device_write(address: int, size: int, data: int) -> None:
            if asic.covers(address):
                asic.write(address, size, data)
                return
            if jx.covers(address):
                jx.write(address, size, data)
                return
            device_writes.append((address, size, data))

        cpu.set_device(device_read, device_write)
        cpu.enable_coverage(args.base, len(image))

        cpu.reset(args.entry)
        cpu.set_reg(I960.FP, args.stack)
        cpu.set_reg(I960.SP, args.stack + 64)

        host = Host(cpu) if args.host else None
        started = False

        executed = 0
        seen: Counter[int] = Counter()
        while executed < args.steps:
            executed += cpu.run(args.chunk)
            # The timers run off the cycle counter, so they only need bringing
            # forward once a slice rather than once an instruction.
            jx.advance(cpu.cycles)
            seen[cpu.ip] += 1
            # Start the channels once the module has finished booting, which
            # it signals by settling in the scheduler loop.
            if host and not started and executed >= args.steps // 4:
                started = True
                print(f"; host       started {host.start_all()} channels")
            if cpu.stop_reason:
                break

        print(f"; entry      {args.entry:#010x}")
        print(f"; executed   {cpu.instructions} instructions, "
              f"{cpu.cycles} cycles")
        print(f"; stopped    {STOP_NAMES.get(cpu.stop_reason)} at {cpu.ip:#010x}")
        if cpu.last_error():
            print(f"; reason     {cpu.last_error()}")
        if cpu.stop_reason == 1:
            print(f"; opcode     {cpu.trap_opcode:#010x} "
                  f"at {cpu.trap_address:#010x}")

        covered = sum(1 for byte in cpu.coverage() if byte)
        print(f"; covered    {covered} instruction addresses in the map")
        print("; sampled addresses:")
        for address, count in seen.most_common(8):
            print(f";   {address:#010x}  {count}")

        if host:
            print("; channels:")
            for channel in range(6):
                block = channel_struct(channel)
                transmit = cpu.read(block + 0x3C0)
                print(f";   {channel}  handler {cpu.read(block + 0x10):#010x}"
                      f"  datapump message {cpu.read(transmit, 2):#06x}")
            for message in host.collect():
                print(f";   reply: {message}")

        print("; task blocks:")
        for index in range(TASK_COUNT):
            block = TASK_BASE + index * TASK_STRIDE
            entry = cpu.read(block)
            print(f";   {index:2}  {block:#010x}  entry {entry:#010x}"
                  f"{'  (null handler)' if entry == NULL_TASK else ''}"
                  f"  tx {cpu.read(block + TASK_TX):#010x}"
                  f"  rx {cpu.read(block + TASK_RX):#010x}")

        print("; jx peripherals:")
        for line in jx.summary():
            print(f";   {line}")
        if jx.unknown_reads:
            print("; unknown jx reads:")
            for address, count in jx.unknown_reads.most_common(8):
                print(f";   {address:#010x}  {count}")

        if asic.log:
            print("; asic:")
            for line in asic.log:
                print(f";   {line}")
        print("; handshake lanes: " +
              ", ".join(str(lane.step) for lane in asic.lanes))
        if asic.unknown_reads:
            print("; unknown asic reads:")
            for address, count in asic.unknown_reads.most_common(8):
                print(f";   {address:#010x}  {count}")
        if asic.unknown_writes:
            print("; unknown asic writes:")
            for address, size, data in asic.unknown_writes[:8]:
                print(f";   {address:#010x}  {size}  {data:#010x}")

        if device_reads:
            print("; device reads:")
            for address, count in device_reads.most_common(12):
                print(f";   {address:#010x}  {count}")
        if device_writes:
            print("; device writes:")
            for address, size, data in device_writes[:12]:
                print(f";   {address:#010x}  {size}  {data:#010x}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
