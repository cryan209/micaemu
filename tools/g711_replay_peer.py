#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""A block-protocol far end that replays a recorded caller: for each
160-octet block read, the next block of a capture - mica_line's or
the caller-side artifact recorded by mica_sip.py's --capture-dir. Pass
the capture path as this script's first argument."""

import sys

BLOCK = 160
data = open(sys.argv[1], "rb").read()
source, sink = sys.stdin.buffer, sys.stdout.buffer
for offset in range(0, len(data) - BLOCK + 1, BLOCK):
    if len(source.read(BLOCK)) < BLOCK:
        break
    sink.write(data[offset:offset + BLOCK])
    sink.flush()
