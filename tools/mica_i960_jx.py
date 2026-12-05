#!/usr/bin/env python3
"""The i960JD's on-chip peripherals, as far as the Portware uses them.

These are part of the CPU, not the board, but they are not part of the MAME
core either - MAME models an i960KA/KB, which has none of this - so they live
here alongside the ASIC model.

Only the timer unit is modelled as hardware.  Everything else is recorded:
what the firmware wrote, and where, so the next thing it waits on can be
identified the same way the ASIC handshake was.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field

# The Jx timer unit.  Two identical timers, sixteen bytes apart, laid out
# exactly as the firmware at 0xFEF2D038 programs them.
TIMER_BASE = 0xFF000300
TIMER_STRIDE = 0x10
TIMER_COUNT = 2
TRR, TCR, TMR = 0x00, 0x04, 0x08     # reload, count, mode

# TMR bits.  The firmware writes 0x36 to both: enabled, auto-reload, and a
# clock divisor of eight.
TMR_TC = 1 << 0          # terminal count reached, write one to clear
TMR_ENABLE = 1 << 1
TMR_RELOAD = 1 << 2
TMR_SUP = 1 << 3
TMR_CSEL = 0x30          # bits 5:4 select the divisor
CSEL_DIVISORS = {0: 1, 1: 2, 2: 4, 3: 8}

# The memory-mapped register page.  IPND and IMSK are the two the entry code
# at 0xFEF2CF30 clears before it does anything else, which is what identifies
# them.  The 0xFF0081xx writes are consistent with the Jx logical-memory
# configuration registers - a region at 0xFEFF0000 with a 0xFFFF0000 mask,
# which is exactly where the board's shared structures live - but that reading
# is inference from the values, not something the firmware confirms.
IPND = 0xFF008500
IMSK = 0xFF008504
MMR_FIRST, MMR_LAST = 0xFF008000, 0xFF0085FF


@dataclass
class Timer:
    reload_value: int = 0
    count: int = 0
    mode: int = 0
    # Cycle count this timer was last advanced to.
    serviced_cycle: int = 0
    expiries: int = 0

    @property
    def divisor(self) -> int:
        return CSEL_DIVISORS[(self.mode & TMR_CSEL) >> 4]

    def advance(self, cycle: int) -> None:
        """Run the timer forward to `cycle`.

        Driven by CPU cycles rather than by instructions.  The C53 side has
        already shown what the other choice costs: a timer ticked per
        instruction runs slow by the average cycles per instruction, and the
        firmware's own self-check catches it.
        """
        elapsed = cycle - self.serviced_cycle
        self.serviced_cycle = cycle
        if not (self.mode & TMR_ENABLE) or elapsed <= 0:
            return

        ticks = elapsed // self.divisor
        if ticks <= 0:
            return
        if ticks < self.count:
            self.count -= ticks
            return

        # Past zero: latch terminal count, and reload if asked to.
        self.expiries += 1
        self.mode |= TMR_TC
        if self.mode & TMR_RELOAD and self.reload_value:
            remaining = ticks - self.count
            self.count = self.reload_value - (remaining % self.reload_value)
        else:
            self.count = 0
            self.mode &= ~TMR_ENABLE


@dataclass
class JxPeripherals:
    timers: list[Timer] = field(default_factory=lambda: [Timer() for _ in range(TIMER_COUNT)])
    ipnd: int = 0
    imsk: int = 0
    # Registers written but not modelled, kept so they can be identified later.
    other: dict[int, int] = field(default_factory=dict)
    unknown_reads: Counter[int] = field(default_factory=Counter)

    def covers(self, address: int) -> bool:
        if TIMER_BASE <= address < TIMER_BASE + TIMER_COUNT * TIMER_STRIDE:
            return True
        return MMR_FIRST <= address <= MMR_LAST

    def advance(self, cycle: int) -> None:
        for timer in self.timers:
            timer.advance(cycle)

    def _timer(self, address: int) -> tuple[Timer, int] | None:
        offset = address - TIMER_BASE
        if 0 <= offset < TIMER_COUNT * TIMER_STRIDE:
            return self.timers[offset // TIMER_STRIDE], offset % TIMER_STRIDE
        return None

    def read(self, address: int, size: int) -> int:
        found = self._timer(address)
        if found:
            timer, register = found
            if register == TRR:
                return timer.reload_value
            if register == TCR:
                return timer.count
            if register == TMR:
                return timer.mode
        if address == IPND:
            return self.ipnd
        if address == IMSK:
            return self.imsk
        if address in self.other:
            return self.other[address]
        self.unknown_reads[address] += 1
        return 0

    def write(self, address: int, size: int, data: int) -> None:
        found = self._timer(address)
        if found:
            timer, register = found
            if register == TRR:
                timer.reload_value = data
            elif register == TCR:
                timer.count = data
            elif register == TMR:
                # Writing one to the terminal-count bit clears it.
                timer.mode = (data & ~TMR_TC) | (timer.mode & ~data & TMR_TC)
            return
        if address == IPND:
            self.ipnd = data
            return
        if address == IMSK:
            self.imsk = data
            return
        self.other[address] = data

    def summary(self) -> list[str]:
        lines = []
        for index, timer in enumerate(self.timers):
            lines.append(
                f"timer {index}: mode {timer.mode:#04x} "
                f"reload {timer.reload_value:#x} count {timer.count:#x} "
                f"divisor {timer.divisor} expiries {timer.expiries}")
        lines.append(f"ipnd {self.ipnd:#010x} imsk {self.imsk:#010x}")
        for address, value in sorted(self.other.items()):
            lines.append(f"unmodelled {address:#010x} = {value:#010x}")
        return lines
