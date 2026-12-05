#!/usr/bin/env python3
"""Single-step the datapump's cooperative yield and show where it returns.

The yield at 0x4F72 saves AR7/AR6/AR1 into the running task's control block,
follows the block's forward link, and re-enters the next task by pushing that
task's saved PC and returning.  Stepping one instruction at a time is the only
way to see it: the datapump restarts on its first yield, so the interesting
window is a dozen instructions wide and a chunked run steps straight over it.

Usage:  python3 tools/mica_dsp_sched.py [--passes N]
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mica_link as L  # noqa: E402
from mica_host import Host  # noqa: E402

YIELD = 0x4F72
CURSOR, HEAD = 0xEC6A, 0xEC6B   # @6a and @6b at DP 0x1d8
NODES = (0xD9DA, 0xD9FA, 0xDA1A)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", type=Path, default=Path("mica-portware-map.bin"))
    parser.add_argument("--courier-emu", default="../courier-emu")
    parser.add_argument("--passes", type=int, default=2)
    parser.add_argument("--instructions", type=int, default=16)
    args = parser.parse_args()

    native = L.load_courier(args.courier_emu)
    cpu, jx, asic = L.build_i960(args.map.read_bytes())
    if L.run_to_release(cpu, jx, asic, 30_000_000) < 0:
        print("; the i960 never released the DSPs onto the downloader page")
        return 1
    core, _port = L.attach_dsp(cpu, native, run_cycles=4_000_000)
    L.run_downloader(core, cpu, jx)
    Host(cpu).start_all()

    try:
        seen = 0
        while seen < args.passes:
            core.step(1)
            if core.state()["pc"] != YIELD:
                continue
            seen += 1
            print(f"; --- yield {seen}")
            # GREG reads back with its upper byte set, so 0xff00 is GREG 0x00.
            print(f";   GREG {core.register(0x05):#06x}   "
                  f"@6a {core.data(CURSOR):#06x}   @6b {core.data(HEAD):#06x}")
            for node in NODES:
                words = " ".join(f"{core.data(node + i):04x}" for i in range(8))
                print(f";   node {node:#06x}: {words}")
            for _ in range(args.instructions):
                state = core.state()
                print(f";   pc {state['pc']:#06x}  ar1 {state['ar1']:#06x}  "
                      f"ar2 {state['ar2']:#06x}  arp {state['arp']}")
                core.step(1)
    finally:
        core.close()
        cpu.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
