#!/usr/bin/env python3
"""A model of the Cisco MICA ASIC, as far as the firmware pins it down.

Everything here is derived from code that has been read, and each register
says which code established it.  Where the firmware's expectations are known
but the hardware's reasons are not, that is said rather than papered over.

The ASIC is not an active bridge.  It is a window and a set of control
registers: a program-space aperture that points DSP program memory at i960
memory, a per-DSP reset line, and a handshake port.  The i960 side of it lives
at 0x800000.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field

# Registers established from the DSP bringup routine at 0xFEF2D6D0.
RESET = 0x800000        # byte:  bits 0..2 release DSP 0..2
CONFIG = 0x800004       # short: built from the halfword at 0xFEF06000
HANDSHAKE = 0x800008    # dword: three 8-bit lanes, one per DSP
WINDOW = 0x800014       # dword: DSP program-space aperture base >> 11

# The power-on self test at 0xFEF46550 writes these to the window register and
# reads back the low byte, so the register has to behave as storage as well as
# a control.  Its result codes are the 0x80n0 series the firmware stores in
# the per-DSP status words at 0xFEF03408.
POST_PATTERNS = (0x5A5A5A5A, 0xA5A5A5A5)

DSP_COUNT = 3

# The walking-bit handshake at 0xFEF46BC0, as a list of (what the lane must
# present, what the i960 answers with).  The i960 masks every read with 0xBB,
# so bits 2 and 6 are outputs only - the acknowledge - and the other six are
# inputs.  The answer is always the presented bit plus the acknowledge bit for
# its nibble, which is what makes the two halves look like two 4-bit ports:
# three inputs and an acknowledge each, and two modem channels per DSP.
INPUT_MASK = 0xBB
WALK = [
    (0xBB, 0xFF),   # all six inputs, acknowledged on both nibbles
    (0x80, 0xC0),
    (0x20, 0x60),
    (0x10, 0x50),
    (0x08, 0x0C),
    (0x02, 0x06),
    (0x01, 0x05),
]
# After the walk the firmware ORs successive reads together until it has seen
# all six input bits again, then writes 0xBB and returns 0x0FBB for success.
FINAL_PRESENT = 0xBB
SUCCESS = 0x0FBB

# What bits 2 and 6 mean once the walk is over.  The POST established that the
# i960 drives them and the DSP reads them; the datapump says what they carry.
# Its scheduler polls its mailbox only when the bit for the channel it is
# serving is set:
#
#     854e  bit  0, @53     which modem of the pair
#     854f  lamm @5b        the lane, read back through the DSP's port 0x5B
#     8551  bsar 4          the odd channel lives in the high nibble
#     8552  and  #00000004
#     8554  bcnd 8572, eq   clear -> do not look at the mailbox
#     8556  call 8595       set -> read it
#
# and the i960 sets it as the last act of posting a message, from 0xFEF31F8C,
# writing exactly this bit into the lane for the channel's DSP.  Sending the
# same setup to each channel in turn walks the value 0x04, 0x44, 0x444,
# 0x4444, 0x44444, 0x444444: one nibble per channel, low nibble the even
# channel of a DSP's pair and high nibble the odd one.
DOORBELL_BIT = 0x04             # within a channel's nibble
ODD_CHANNEL_SHIFT = 4           # the odd channel of a pair, within its lane


@dataclass
class Lane:
    """One DSP's 8-bit handshake lane.

    The responder is really the C53 running the diagnostic image that the
    window at 0x800014 has just mapped into its program space - so this is a
    stand-in for that firmware, not for ASIC silicon.  Replacing it with the
    actual diagnostic running in the C5x core is the honest version.
    """

    step: int = 0
    # Bits 2 and 6 of this lane, once the walk has finished: the mailbox
    # doorbells for the DSP's two modem channels.
    doorbell: int = 0

    def reset(self) -> None:
        self.step = 0
        self.doorbell = 0

    def present(self) -> int:
        if self.step < len(WALK):
            return WALK[self.step][0]
        return FINAL_PRESENT

    def answered(self, value: int) -> None:
        if self.step < len(WALK) and value == WALK[self.step][1]:
            self.step += 1


@dataclass
class Asic:
    """The 0x800000 register block."""

    lanes: list[Lane] = field(default_factory=lambda: [Lane() for _ in range(DSP_COUNT)])
    reset_register: int = 0
    config: int = 0
    window: int = 0
    # Anything at 0x800000 that is not one of the registers above.
    unknown_reads: Counter[int] = field(default_factory=Counter)
    unknown_writes: list[tuple[int, int, int]] = field(default_factory=list)
    log: list[str] = field(default_factory=list)

    def read(self, address: int, size: int) -> int:
        if address == HANDSHAKE:
            value = 0
            for index, lane in enumerate(self.lanes):
                if self.released(index):
                    value |= lane.present() << (index * 8)
            return value
        if address == RESET:
            return self.reset_register
        if address == CONFIG:
            return self.config
        if address == WINDOW:
            return self.window
        self.unknown_reads[address] += 1
        return 0

    def write(self, address: int, size: int, data: int) -> None:
        if address == HANDSHAKE:
            for index, lane in enumerate(self.lanes):
                byte = (data >> (index * 8)) & 0xFF
                if not self.released(index) or not byte:
                    continue
                # The two uses separate by their bits, which is sturdier
                # than separating them by phase: every answer in the walk
                # carries at least one input bit, and a doorbell carries
                # nothing but bits 2 and 6.
                if byte & INPUT_MASK:
                    lane.answered(byte)
                else:
                    lane.doorbell |= byte
            return
        if address == RESET:
            previous = self.reset_register
            self.reset_register = data & 0xFF
            # Releasing a DSP restarts whatever is in its program space, which
            # is what puts the lane back at the start of the walk.
            for index, lane in enumerate(self.lanes):
                bit = 1 << index
                if (data & bit) and not (previous & bit):
                    lane.reset()
                    self.log.append(f"DSP {index} released")
                elif (previous & bit) and not (data & bit):
                    self.log.append(f"DSP {index} held in reset")
            return
        if address == CONFIG:
            self.config = data
            return
        if address == WINDOW:
            self.window = data
            if data in POST_PATTERNS:
                self.log.append(f"window register self test, wrote {data:#010x}")
            else:
                self.log.append(f"program window -> {data << 11:#010x}")
            return
        self.unknown_writes.append((address, size, data))

    # -- the doorbell, from the DSP's side ---------------------------------
    def doorbell(self, index: int) -> int:
        """Lane `index` as the DSP reads it through its port 0x5B."""
        if not 0 <= index < DSP_COUNT:
            return 0
        return self.lanes[index].doorbell

    def clear_doorbell(self, index: int, bits: int) -> None:
        """A DSP write to its port 0x5B, read as write-one-to-clear.

        This half is inferred, not observed.  `0x85BF` - the tail of the
        poll routine, after it has read the mailbox - writes exactly the
        doorbell bit back with the same nibble select, and the i960 never
        clears what it sets, so the DSP has to.  Write-one-to-clear is the
        reading that makes those two facts fit; the power-on walk does not
        exercise it, so nothing here proves it.
        """
        if 0 <= index < DSP_COUNT:
            self.lanes[index].doorbell &= ~(bits & 0xFF)

    def released(self, index: int) -> bool:
        return bool(self.reset_register & (1 << index))

    def covers(self, address: int) -> bool:
        """The ASIC answers its own page; the rest of the board does not."""
        return 0x800000 <= address < 0x801000
