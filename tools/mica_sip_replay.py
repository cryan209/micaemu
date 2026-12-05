#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Replay a call's RTP arrivals (mica_sip.py --trace-dir) through the jitter
buffer and clock follower, offline, and report what the call would have
lost. The arrivals are the ones recorded; the ticks are simulated from the
follower's periods, starting when the recorded call's first tick came.

    python3 tools/mica_sip_replay.py .build/calls/rtp-*.txt [--buffer-ms 40]
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mica_sip import BLOCK, Follower, JitterBuffer  # noqa: E402


def replay(path: str, buffer_ms: float) -> str:
    arrivals, first_tick = [], None
    for line in open(path):
        fields = line.split()
        if fields[0] == "r":
            arrivals.append((float(fields[1]), int(fields[3]), int(fields[4])))
        elif fields[0] == "t" and first_tick is None:
            first_tick = float(fields[1])
    jitter = JitterBuffer(int(buffer_ms * 8))
    follower = Follower(jitter.target)
    tick, period, index, ticks = first_tick, 0.02, 0, 0
    floors, trims, depths = [], [], []
    end = arrivals[-1][0]
    while tick <= end:
        while index < len(arrivals) and arrivals[index][0] <= tick:
            _, timestamp, octets = arrivals[index]
            jitter.push(timestamp, b"\x00" * octets)
            index += 1
        block, depth = jitter.pop()
        period = follower.period(depth if block is not None else None)
        if block is not None:
            depths.append(depth)
        if follower.floor is not None and (not floors or follower.ticks == 0):
            floors.append(follower.floor)
            trims.append(follower.trim * 1e6)
        tick += period
        ticks += 1
    last_floor = floors[-1] / 8 if floors else 0
    return ("%s: %.0f s, %d packets; stretches %d (%d ms of delay added), missing samples %d, late %d; "
            "final floor %.0f ms, depth max %.0f ms, trim range %+.0f..%+.0f ppm" %
            (os.path.basename(path), ticks * 0.02, len(arrivals), jitter.stretches,
             jitter.stretches * BLOCK // 8, jitter.missing, jitter.late, last_floor,
             max(depths) / 8 if depths else 0, min(trims or [0]), max(trims or [0])))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("traces", nargs="+")
    parser.add_argument("--buffer-ms", type=float, default=40.0)
    args = parser.parse_args()
    for path in args.traces:
        print(replay(path, args.buffer_ms))
    return 0


if __name__ == "__main__":
    sys.exit(main())
