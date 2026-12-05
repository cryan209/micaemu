#!/usr/bin/env python3
"""Run the reconstructed MICA TMS320C53 datapump in the CourierEmu C5x core.

The image is the one `mica_dsp_analyze.py` rebuilds from the Portware sparse
map.  MICA's board I/O lives at memory-mapped registers 0x50..0x52 rather than
on the Courier's mailbox, so this harness reports what the firmware does with
them instead of pretending to be a Courier ASIC.
"""

from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path
import sys

HOST_PORT = (0x50, 0x51, 0x52)
IRQ_RINT = 4
RINT_VECTOR = 0x000A
RESET_VECTOR = 0x0000


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "image", nargs="?", type=Path,
        default=Path("artifacts/mica-c53/mica-c53-program-64k.bin"),
    )
    parser.add_argument("--courier-emu", default="../courier-emu")
    parser.add_argument("--steps", type=int, default=2_000_000)
    parser.add_argument("--chunk", type=int, default=1000)
    parser.add_argument(
        "--patience", type=int, default=0x40000,
        help="cycles without serial or PC progress before calling it stalled",
    )
    parser.add_argument(
        "--clock", type=int, default=40_000_000,
        help="C53 CPU clock; the frame period is this divided by 8000",
    )
    parser.add_argument(
        "--serial", type=int, default=0,
        help="run the TDM frame clock and queue this many idle PCM octets",
    )
    parser.add_argument(
        "--entry", type=lambda v: int(v, 0), default=None,
        help="start here instead of following the reset vector",
    )
    args = parser.parse_args()

    project = Path(args.courier_emu).resolve()
    sys.path.insert(0, str(project))
    try:
        from courier_emu.dsp import NativeC5x
    except ImportError as error:
        parser.error(f"cannot import courier_emu.dsp from {project}: {error}")

    program = args.image.read_bytes()
    # A C53: its SARAM sits at program 0x4000, which the image skips.  As a
    # C51 the core would map SARAM over the datapump's code at 0x2000.
    core = NativeC5x.from_program(0x0000, program, model="c53")
    try:
        # The datapump is linked at 0x0000..0xd5c0, so the Courier's
        # 0x8000-0xfeff shared program/data window does not apply here.
        core.library.courier_c5x_set_shared_window(core.handle, 0xFFFF, 0x0000)
        core.set_mpmc_pin(1)
        core.reset()
        if args.entry is not None:
            core.step(1)
            print(f"; forcing entry {args.entry:#06x} is not supported by the "
                  f"core; reset vector was {core.state()['pc']:#06x}")

        if args.serial:
            # The board's TDM port is what raises RINT; without a frame clock
            # the firmware parks on the IFR poll at 0x80da.  MICA packs two
            # DS0 samples per 16-bit frame, so the port runs in word mode.
            # The frame-rate check at 0x80cd reloads TIM from PRD=0xffff,
            # waits one frame, and averages 256 readings: it is measuring CPU
            # cycles per serial frame, and demands 0x137e +/- 0x2ca, i.e.
            # 4276..5704.  A 40 MHz C53 with 8 kHz frames gives 5000.
            core.configure_digital_pcm(True, clock_hz=args.clock)
            core.configure_line_frame_interrupt(IRQ_RINT, RINT_VECTOR)
            core.queue_g711_rx(bytes([0xFF]) * args.serial)

        previous_rx = -1
        seen: Counter[int] = Counter()
        stalled_at = None
        executed = 0
        idle = 0
        previous = None
        while executed < args.steps:
            core.step(args.chunk)
            executed += args.chunk
            pc = core.state()["pc"]
            seen[pc] += 1
            # Waiting on a TDM frame parks the PC on an IFR poll for a whole
            # frame at a time, and `rpt #8000` parks it for 32769 cycles, so
            # neither a repeated PC nor a still one means stuck.  Serial
            # traffic is the liveness signal: a real stall makes no progress
            # and takes no more frames.
            progress = core.serial_state()["drr_reads"]
            idle = idle + 1 if (pc == previous and progress == previous_rx) else 0
            previous, previous_rx = pc, progress
            if idle * args.chunk > args.patience:
                stalled_at = pc
                break

        state = core.state()
        print(f"; executed ~{executed} cycles")
        print(f"; pc={state['pc']:#06x} arp={state['arp']} dp={state['dp']:#05x}")
        print(f"; greg={core.register(0x05):#06x}")
        for port in HOST_PORT:
            print(f"; host register @{port:02x} = {core.register(port):#06x}"
                  f" (data {core.data(port):#06x})")
        if stalled_at is not None:
            print(f"; settled around {stalled_at:#06x}")
        print("; hottest sampled addresses:")
        for pc, count in seen.most_common(8):
            print(f";   {pc:#06x}  {count}")
    finally:
        core.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
