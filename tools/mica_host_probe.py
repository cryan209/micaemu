#!/usr/bin/env python3
"""Probe IOS->Portware commands during the C53 initialization window.

Each probe boots a fresh i960/C53 pair, places one command in the module's
real host receive queue before the C53 downloader runs, then advances both
cores until the datapump has completed its two per-channel mailbox polls.
The report deliberately records effects instead of assigning command names.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import mica_link as L
from mica_host import Host, channel_shared, channel_struct, host_rx, host_tx, TO_HOST


def probe(image: bytes, native: type, word: int, body: list[int], cycles: int,
          dsp_index: int) -> dict[str, object]:
    cpu, jx, asic = L.build_i960(image)
    core = None
    try:
        released = L.run_to_release(cpu, jx, asic, 30_000_000)
        if released < 0:
            raise RuntimeError("the i960 never released the DSPs")
        host = Host(cpu)
        before_handler = cpu.read(channel_struct(0) + 0x10, 4)
        before = bytes(cpu.read(channel_struct(0) + i, 1) for i in range(0x3d4))
        if not host.send(0, [word, *body]):
            raise RuntimeError("host receive queue was occupied")
        core, port = L.attach_dsp(cpu, native, run_cycles=cycles,
                                  dsp_index=dsp_index)
        handoff = L.run_downloader(core, cpu, jx)
        if handoff is None:
            raise RuntimeError("the downloader did not finish")
        remaining = max(0, cycles - handoff[0])
        for _ in range(remaining // 2_000):
            core.step(2_000)
            cpu.run(2_000)
            jx.advance(cpu.cycles)
        dsp_in = channel_shared(0) + TO_HOST
        return {
            "word": word,
            "host_consumed": cpu.read(host_rx(0), 2),
            "handler_before": before_handler,
            "handler_after": cpu.read(channel_struct(0) + 0x10, 4),
            "state": cpu.read(channel_struct(0) + 2, 2),
            "changed": [i for i, value in enumerate(before)
                        if cpu.read(channel_struct(0) + i, 1) != value],
            "host_header": cpu.read(host_tx(0), 2),
            "host_body": [cpu.read(host_tx(0) + 2 + i * 2, 2) for i in range(6)],
            "dsp_header": cpu.read(dsp_in, 2),
            "dsp_body": [cpu.read(dsp_in + 2 + i * 2, 2) for i in range(4)],
            "writes": [t for t in port.transfers if t[0] == "write"],
            "stop": cpu.stop_reason,
        }
    finally:
        if core is not None:
            core.close()
        cpu.close()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", type=Path, default=Path("mica-portware-map.bin"))
    parser.add_argument("--courier-emu", default="../courier-emu")
    parser.add_argument("--opcode", type=lambda x: int(x, 0), default=0x07)
    parser.add_argument("--opcodes")
    parser.add_argument("--parameters", default="0-0x4a")
    parser.add_argument("--body", type=lambda x: int(x, 0), default=0)
    parser.add_argument("--cycles", type=int, default=3_000_000)
    parser.add_argument("--dsp-index", type=int, choices=range(3), default=0)
    args = parser.parse_args()

    if "-" in args.parameters:
        first, last = (int(x, 0) for x in args.parameters.split("-", 1))
        parameters = range(first, last + 1)
    else:
        parameters = [int(x, 0) for x in args.parameters.split(",")]

    image = args.map.read_bytes()
    native = L.load_courier(args.courier_emu)
    if args.opcodes:
        if "-" in args.opcodes:
            first, last = (int(x, 0) for x in args.opcodes.split("-", 1))
            words = range(first, last + 1)
        else:
            words = [int(x, 0) for x in args.opcodes.split(",")]
    else:
        words = ((parameter << 8) | args.opcode for parameter in parameters)

    for word in words:
        result = probe(image, native, word, [args.body], args.cycles,
                       args.dsp_index)
        changed = (result["handler_after"] != result["handler_before"]
                   or result["state"] != 0
                   or result["dsp_header"] != 0
                   or result["host_header"] != 0)
        if changed:
            print(f"{word:#06x} handler {result['handler_before']:#010x} -> "
                  f"{result['handler_after']:#010x} state {result['state']:#06x} "
                  f"DSP [{result['dsp_header']:#06x}] "
                  f"{' '.join(f'{x:04x}' for x in result['dsp_body'])} "
                  f"host [{result['host_header']:#06x}] "
                  f"{' '.join(f'{x:04x}' for x in result['host_body'])} "
                  f"changed {result['changed'][:16]} "
                  f"writes {[f'{x[1]:#010x}' for x in result['writes']]} "
                  f"stop {result['stop']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
