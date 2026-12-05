#!/usr/bin/env python3
"""Rebuild the MICA Portware address space from the FE records in an IOS image.

The Portware object starts with an `ED DE ED C0` magic followed by a chain of
records:

    FE <24-bit destination address> <32-bit big-endian length> <payload>

terminated by eight zero bytes.  The encoder omits runs of zero bytes rather
than paying for them: the longest zero run kept inside a record payload is 11
bytes, while the smallest gap between consecutive records is 7, so every gap
in the chain is a run of zeros.  Filling gaps with anything else (0xFF, say)
corrupts the image wherever the firmware actually reads those bytes.
"""

from __future__ import annotations

import argparse
from hashlib import sha256
from pathlib import Path

MAGIC = b"\xed\xde\xed\xc0"
DEFAULT_OBJECT = 0x0206B420
MAP_BASE = 0xF00000
MAP_TOP = 0x1000000


def walk(image: bytes, start: int) -> list[tuple[int, int, int]]:
    """Every (file offset, destination address, length) in the record chain."""
    records: list[tuple[int, int, int]] = []
    cursor = start
    while cursor + 8 <= len(image) and image[cursor] == 0xFE:
        address = int.from_bytes(image[cursor + 1 : cursor + 4], "big")
        length = int.from_bytes(image[cursor + 4 : cursor + 8], "big")
        if length > 0x100000:
            raise ValueError(
                f"implausible record length {length:#x} at {cursor:#010x}"
            )
        records.append((cursor + 8, address, length))
        cursor += 8 + length
    return records


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "image", nargs="?", type=Path,
        default=Path("c3620-a3jk8s-mz.122-26c.image"),
    )
    parser.add_argument("-o", "--output", type=Path,
                        default=Path("mica-portware-map.bin"))
    parser.add_argument(
        "--object", type=lambda v: int(v, 0), default=DEFAULT_OBJECT,
        help="file offset of the ED DE ED C0 object header",
    )
    args = parser.parse_args()

    image = args.image.read_bytes()
    if image[args.object : args.object + 4] != MAGIC:
        parser.error(
            f"no ED DE ED C0 magic at {args.object:#010x} in {args.image}"
        )
    records = walk(image, args.object + len(MAGIC))
    if not records:
        parser.error("the record chain is empty")

    end = records[-1][0] + records[-1][2]
    if image[end : end + 8] != bytes(8):
        parser.error(
            f"the chain at {end:#010x} does not end with a zero terminator"
        )

    low = min(address for _, address, _ in records)
    high = max(address + length for _, address, length in records)
    if low < MAP_BASE or high > MAP_TOP:
        parser.error(
            f"records span {low:#08x}..{high:#08x}, outside the "
            f"{MAP_BASE:#08x}..{MAP_TOP:#08x} map"
        )

    memory = bytearray(MAP_TOP - MAP_BASE)
    covered = 0
    for offset, address, length in records:
        start = address - MAP_BASE
        memory[start : start + length] = image[offset : offset + length]
        covered += length

    args.output.write_bytes(memory)
    gaps = [
        records[i][1] - (records[i - 1][1] + records[i - 1][2])
        for i in range(1, len(records))
    ]
    interior = [gap for gap in gaps if 0 < gap < 0x1000]
    print(f"; object      {args.object:#010x}  {args.image}")
    print(f"; records     {len(records)}")
    print(f"; chain       {args.object + 4:#010x}..{end:#010x}"
          f"  ({end - args.object - 4} bytes)")
    print(f"; addresses   {low:#08x}..{high:#08x}")
    print(f"; map         {MAP_BASE:#08x}..{MAP_TOP:#08x}"
          f"  -> {args.output}")
    print(f"; covered     {covered} bytes in records,"
          f" {sum(interior)} bytes of omitted zeros")
    print(f"; sha256      {sha256(bytes(memory)).hexdigest()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
