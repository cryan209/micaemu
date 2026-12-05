#!/usr/bin/env python3
"""Where the profiled mica_line spent its time, by function and by line.

    make -C native profile
    PROF_OUT=prof.txt .build/mica_line_prof --seconds 30 -- PEER...
    python3 tools/profile_report.py prof.txt

Addresses are symbolised with atos against the dSYM the profile target
builds, innermost inlined frame first; "function" is the outermost frame,
the one that was really running.
"""
import collections
import re
import subprocess
import sys
lines = open(sys.argv[1]).read().split()
dsym = sys.argv[2] if len(sys.argv) > 2 else ".build/mica_line_prof.dSYM/Contents/Resources/DWARF/mica_line_prof"
slide = int(lines[1], 16); pcs = [int(x, 16) for x in lines[2:]]
cnt = collections.Counter(pcs); addrs = sorted(cnt)
out = subprocess.run(["atos", "-o", dsym, "-l", hex(0x100000000 + slide), "-i"] + [hex(a) for a in addrs],
                     capture_output=True, text=True).stdout
blocks = out.strip("\n").split("\n\n")
by_line = collections.Counter(); by_outer = collections.Counter(); ext = 0
for a, b in zip(addrs, blocks):
    frames = b.strip().splitlines()
    if frames[0].startswith("0x"): ext += cnt[a]; continue
    m = re.search(r"\((\S+):(\d+)\)", frames[0])
    by_line[f"{m.group(1)}:{m.group(2)}" if m else frames[0][:50]] += cnt[a]
    by_outer[frames[-1].split(" (in ")[0][:60]] += cnt[a]
total = len(pcs) - ext
print(f"{total} samples in the binary ({ext} in the profiler's signal path, excluded)")
print("-- by function"); [print(f"{c*100/total:5.1f}% {f}") for f, c in by_outer.most_common(14)]
print("-- by line"); [print(f"{c*100/total:5.1f}% {l}") for l, c in by_line.most_common(30)]
