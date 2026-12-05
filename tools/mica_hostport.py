#!/usr/bin/env python3
"""The C53 side of the ASIC: the host port at forced MMRs 0x50..0x52, and
the handshake lane at 0x5B.

This is the aperture the DSP steers onto i960 memory.  The Courier has nothing
like it - its host mailbox is a pair of holding registers on I/O ports - so
CourierEmu's C5x core routes 0x50..0x5F into the I/O space but has no device
behind them.  This is that device, and it reads and writes the i960's address
space through the running I960 instance, which is what joins the two cores.

The protocol is spelled out completely by the downloader image, whose 241
words do nothing else:

    @51  write   the window page: an i960 address >> 11.  The firmware, not
                 the hardware, increments it when the offset wraps a page,
                 so this model must not do so itself.
    @50  read    bit 0x80 set means the port is ready; bits 0..1 identify
                 which of the three physical DSPs owns this port
    @50  write   word_offset + (count << 11), plus 0x8000 when the DSP is
                 writing to i960 memory rather than reading from it
    @52          the data port: count+1 words, in whichever direction the
                 request asked for

The same shift by 11 appears on the i960 side, which writes its own window
register at 0x800014 with a base >> 11, and a page is 0x800 bytes - 1024
words - which is why the offset is masked to 0x3FF.

`0x5B` is the same register the i960 sees at `0x800008` - one 8-bit lane per
DSP, two modem channels to a lane - and it is what gates the datapump's
mailbox poll.  It is routed here because it arrives the same way the host
port does, through the C5x core's I/O space, and because this is already the
place where the two sides of the ASIC meet.

Three things here are assumptions, not findings, and all are marked in the
code: how the page register's missing upper address bits are supplied, when
the ready bit is allowed to be clear, and that a DSP write to `0x5B` clears
the bits it names.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field

STATUS = 0x50       # ready, and the request register
PAGE = 0x51         # i960 address >> 11
DATA = 0x52         # the data port
DOORBELL = 0x5B     # the DSP's end of the ASIC handshake lane at 0x800008

READY = 0x0080      # in a @50 read
DSP_INDEX_MASK = 0x0003
WRITE_DIRECTION = 0x8000    # in a @50 write
OFFSET_MASK = 0x03FF        # 1024 words to a page
COUNT_SHIFT = 11
PAGE_BYTES = 0x800

# The page register is 16 bits and the addresses the firmware computes need
# 21, so something has to supply the rest.  Running both sides answers it.
#
# The window is the **512K at 0xFEF80000, in 256 pages of 0x800 bytes, and
# @51 indexes it with its low eight bits.**  Three independent uses agree:
#
#   the downloader's first act is @51 = 0x01FF, word offset 0x3C8, and page
#     0xFF of this region is 0xFEFFF800, so that is 0xFEFFFF90 - the
#     parameter block the i960 builds during bringup;
#   loading @51 from 0xFEFC6A00 >> 11 gives 0x1FDF8D, and page 0x8D is
#     0xFEFC6800, where the payload is;
#   the running datapump uses @51 = 0x00FD with word offsets 0x200 and
#     0x240, and page 0xFD is 0xFEFFE800, so those are 0xFEFFEC00 and
#     0xFEFFEC80 - channel 1's mailbox pair in the shared array whose base
#     0xFEFFE800 the i960 hands the DSP at 0xFEFFFF94.
#
# **This corrects the earlier reading** of nine bits over the 1M at
# 0xFEF00000.  That reading was built from the first two uses only, and it
# fits them just as well, because their pages happen to have bit 8 set and
# the two regions coincide above 0xFEF80000.  The datapump's page 0x00FD
# does not have bit 8, and under the old reading it resolved to 0xFEF7E800 -
# 512K low, inside the i960's task memory, where nothing ever answered it.
# That, and not a mailbox mismatch, is why the two sides never met.
#
# So the high address bits come from outside the page register, which is the
# ASIC's business.  Whether that base is fixed in the ASIC or selected by the
# i960 through 0x800014 is still not established - only its value is.
REGION_BASE = 0xFEF80000
PAGE_MASK = 0x00FF
TRACE_BASE = 0xFEFFE800


@dataclass
class HostPort:
    """One C53's host port, bridged to an i960.

    `i960` is an I960 from mica_i960; the port reads and writes its bus, which
    is what the ASIC does on the real board.
    """

    i960: object
    dsp_index: int = 0
    # The ASIC, when this port is also to carry the handshake lane at 0x5B.
    # Without one the port answers 0x5B as an unmodelled register reads -
    # zero - which is what it did before the lane was wired up.
    asic: object | None = None
    region_base: int = REGION_BASE
    page: int = 0
    # Words waiting to be handed to the DSP through @52.
    inbound: list[int] = field(default_factory=list)
    # Where an outbound transfer is writing, and how many words are left.
    outbound_address: int = 0
    outbound_remaining: int = 0
    requests: Counter[str] = field(default_factory=Counter)
    transfers: list[tuple[str, int, int]] = field(default_factory=list)
    # Non-empty transfers are the useful protocol trace.  Polls of a zero
    # mailbox header dominate `transfers`, so retain payloads separately and
    # omit those empty polls.  Writes are accumulated as @52 receives them.
    payloads: list[tuple[str, int, tuple[int, ...]]] = field(default_factory=list)
    outbound_payload: list[int] = field(default_factory=list)
    outbound_start: int = 0
    # Set when a request names an address the i960 bus does not answer.
    faults: list[int] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not 0 <= self.dsp_index < 3:
            raise ValueError("dsp_index must identify DSP 0, 1 or 2")

    def covers(self, port: int) -> bool:
        if port == DOORBELL:
            return self.asic is not None
        return port in (STATUS, PAGE, DATA)

    # -- address arithmetic ------------------------------------------------
    def address(self, offset_words: int) -> int:
        """The i960 byte address a page and word offset name."""
        return (self.region_base + (self.page & PAGE_MASK) * PAGE_BYTES
                + offset_words * 2)

    # -- the port ----------------------------------------------------------
    def read(self, port: int) -> int:
        if port == STATUS:
            # Always ready.  The real ready bit is the ASIC arbitrating
            # between three DSPs and the i960, and nothing established says
            # when it goes away; a port that is never busy runs the firmware
            # but does not reproduce its waiting.
            return READY | (self.dsp_index & DSP_INDEX_MASK)
        if port == DATA:
            if self.inbound:
                return self.inbound.pop(0)
            # Reading past the end of a transfer. Not something the firmware
            # does, so it means this model has the count wrong.
            self.requests["overread"] += 1
            return 0
        if port == PAGE:
            return self.page
        if port == DOORBELL:
            return self.asic.doorbell(self.dsp_index)
        return 0

    def write(self, port: int, value: int) -> None:
        if port == DOORBELL:
            self.asic.clear_doorbell(self.dsp_index, value)
            return
        if port == PAGE:
            self.page = value & 0xFFFF
            return
        if port == STATUS:
            self.request(value)
            return
        if port == DATA:
            if self.outbound_remaining > 0:
                self.i960.write(self.outbound_address, value, 2)
                self.outbound_payload.append(value & 0xFFFF)
                self.outbound_address += 2
                self.outbound_remaining -= 1
                if (self.outbound_remaining == 0
                        and self.outbound_start >= TRACE_BASE
                        and any(self.outbound_payload)):
                    self.payloads.append(("write", self.outbound_start,
                                          tuple(self.outbound_payload)))
            else:
                self.requests["unexpected write"] += 1
            return

    def request(self, value: int) -> None:
        """A word written to @50: offset, count and direction."""
        offset = value & OFFSET_MASK
        count = ((value & ~WRITE_DIRECTION) >> COUNT_SHIFT) + 1
        address = self.address(offset)
        writing = bool(value & WRITE_DIRECTION)

        if writing:
            self.outbound_address = address
            self.outbound_start = address
            self.outbound_remaining = count
            self.outbound_payload = []
            self.requests["write"] += 1
        else:
            self.inbound = [self.i960.read(address + i * 2, 2) for i in range(count)]
            if address >= TRACE_BASE and any(self.inbound):
                self.payloads.append(("read", address, tuple(self.inbound)))
            self.requests["read"] += 1
        self.transfers.append(("write" if writing else "read", address, count))
        if self.i960.stop_reason == 4:      # the i960 bus did not answer
            self.faults.append(address)

    def summary(self) -> list[str]:
        lines = [f"requests: " + ", ".join(
            f"{name} {count}" for name, count in sorted(self.requests.items()))]
        if self.transfers:
            first = self.transfers[0]
            last = self.transfers[-1]
            lines.append(f"first transfer: {first[0]} {first[2]} words at {first[1]:#010x}")
            lines.append(f"last transfer:  {last[0]} {last[2]} words at {last[1]:#010x}")
        if self.faults:
            lines.append(f"{len(self.faults)} transfers hit unmapped i960 addresses")
        return lines
