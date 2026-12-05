#!/usr/bin/env python3
"""Extract and disassemble the two MICA C53 bootstrap images.

The Portware sparse map drops the leading FE byte from runtime addresses, so
FEFC6000 is file/VMA FC6000, at offset 0xC6000 in mica-portware-map.bin as
tools/pw_extract.py writes it (map base FEF00000).
This script reuses the standalone C5x decoder from the sibling courier-emu
project because MICA's TMS320C53 is instruction-compatible with that C52 work.
"""

from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys


BOOT_IMAGES = (
    ("diagnostic", 0xFEFC6000, 0x682, 0x4000),
    ("downloader", 0xFEFC6800, 0x1E2, 0x4000),
)
MAP_BASE = 0xFEF00000
PAYLOAD_ADDRESS = 0xFEFC69F0
PAYLOAD_SEGMENTS = 3


def words_from(data: bytes) -> list[int]:
    if len(data) & 1:
        raise ValueError("C5x image has an odd byte length")
    return [data[i] | data[i + 1] << 8 for i in range(0, len(data), 2)]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("map", nargs="?", default="mica-portware-map.bin")
    parser.add_argument(
        "--courier-emu", default="../courier-emu",
        help="path to the sibling project containing tools/c5x_disasm.py",
    )
    parser.add_argument("--extract-dir", type=Path)
    parser.add_argument(
        "--payload-disasm", action="store_true",
        help="also disassemble the reconstructed full datapump program",
    )
    args = parser.parse_args()

    decoder_dir = Path(args.courier_emu).resolve() / "tools"
    sys.path.insert(0, str(decoder_dir))
    try:
        from c5x_disasm import decode
    except ImportError as error:
        parser.error(f"cannot import {decoder_dir / 'c5x_disasm.py'}: {error}")

    sparse_map = Path(args.map).read_bytes()
    if args.extract_dir:
        args.extract_dir.mkdir(parents=True, exist_ok=True)
    for name, address, byte_count, origin in BOOT_IMAGES:
        offset = address - MAP_BASE
        image = sparse_map[offset : offset + byte_count]
        if len(image) != byte_count:
            parser.error(f"{name} image is outside {args.map}")
        if args.extract_dir:
            (args.extract_dir / f"mica-c53-{name}.bin").write_bytes(image)

        values = words_from(image)
        memory = [0xFFFF] * 0x10000
        memory[origin : origin + len(values)] = values
        print(
            f"; {name}: i960 {address:#010x}, {byte_count:#x} bytes, "
            f"C53 program {origin:#06x}..{origin + len(values) - 1:#06x}"
        )
        pc = origin
        limit = origin + len(values)
        while pc < limit:
            instruction = decode(memory, pc)
            encoded = " ".join(f"{word:04x}" for word in instruction.words)
            print(f"{pc:04x}: {encoded:<11} {instruction.text}")
            pc += instruction.size
        print()

    descriptor_offset = PAYLOAD_ADDRESS - MAP_BASE
    cursor = descriptor_offset
    segments: list[dict[str, object]] = []
    while True:
        origin = int.from_bytes(sparse_map[cursor : cursor + 2], "little")
        word_count = int.from_bytes(sparse_map[cursor + 2 : cursor + 4], "little")
        cursor += 4
        # The descriptor list ends with an all-zero sentinel pair; the payload
        # words follow it.  Consuming the sentinel is what aligns the program:
        # segment 0 then starts with the C53 reset vector `b 8000` at 0x0000.
        if not origin and not word_count:
            break
        if not word_count or origin + word_count > 0x10000:
            parser.error(
                f"invalid payload descriptor {len(segments)}: "
                f"origin={origin:#x}, words={word_count:#x}"
            )
        segments.append(
            {"index": len(segments), "origin": origin, "words": word_count}
        )
    if len(segments) != PAYLOAD_SEGMENTS:
        parser.error(
            f"expected {PAYLOAD_SEGMENTS} payload descriptors, "
            f"found {len(segments)}"
        )

    program = bytearray(b"\xff" * 0x20000)
    memory = [0xFFFF] * 0x10000
    for segment in segments:
        origin = int(segment["origin"])
        word_count = int(segment["words"])
        byte_count = word_count * 2
        raw = sparse_map[cursor : cursor + byte_count]
        if len(raw) != byte_count:
            parser.error(f"payload segment {segment['index']} exceeds {args.map}")
        segment["source_address"] = MAP_BASE + cursor
        segment["source_address_hex"] = f"{MAP_BASE + cursor:#010x}"
        segment["byte_count"] = byte_count
        segment["end"] = origin + word_count
        segment["program_range"] = f"{origin:#06x}..{origin + word_count - 1:#06x}"
        segment["sha256"] = sha256(raw).hexdigest()
        program[origin * 2 : (origin + word_count) * 2] = raw
        memory[origin : origin + word_count] = words_from(raw)
        if args.extract_dir:
            path = args.extract_dir / f"mica-c53-program-{origin:04x}.bin"
            path.write_bytes(raw)
            segment["file"] = path.name
        cursor += byte_count

    print("; full datapump descriptors at i960", f"{PAYLOAD_ADDRESS:#010x}")
    for segment in segments:
        print(
            f"; segment {segment['index']}: program "
            f"{int(segment['origin']):#06x}..{int(segment['end']) - 1:#06x}, "
            f"{int(segment['words']):#x} words, source "
            f"{int(segment['source_address']):#010x}"
        )
    print(f"; source end: {MAP_BASE + cursor:#010x}")

    if args.extract_dir:
        flat_path = args.extract_dir / "mica-c53-program-64k.bin"
        flat_path.write_bytes(program)
        manifest = {
            "format": "MICA C53 program image",
            "descriptor_address": f"{PAYLOAD_ADDRESS:#010x}",
            "source_end": f"{MAP_BASE + cursor:#010x}",
            "flat_image": flat_path.name,
            "flat_fill": "0xffff",
            "flat_sha256": sha256(program).hexdigest(),
            "segments": segments,
        }
        (args.extract_dir / "mica-c53-program.json").write_text(
            json.dumps(manifest, indent=2) + "\n"
        )

    if args.payload_disasm:
        print()
        for segment in segments:
            pc = int(segment["origin"])
            limit = int(segment["end"])
            print(f"; datapump segment {pc:#06x}..{limit - 1:#06x}")
            while pc < limit:
                instruction = decode(memory, pc)
                encoded = " ".join(f"{word:04x}" for word in instruction.words)
                print(f"{pc:04x}: {encoded:<11} {instruction.text}")
                pc += instruction.size
            print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
