#!/usr/bin/env python3
"""Run the i960 and a C53 together, joined at the ASIC host port.

This is the first time both sides of that interface are live at once.  The
i960 boots the Portware out of mica_i960_boot; the C53 starts where the real
board starts it, in the downloader page the ASIC maps into its program space
at 0x4000; and the host port at MMRs 0x50..0x52 reads and writes the i960's
memory, which is how the downloader gets the datapump across.

The sequence the board runs, and this reproduces:

    the i960 points its window at 0xFEFC6800 and releases the DSP
    the DSP runs the downloader from program 0x4000
    the downloader reads the segment descriptor at 0xFEFC69F0
    it pulls the three segments through the data port and writes them into
      program memory with BLDP
    it branches to 0x0000, the datapump's reset vector
"""

from __future__ import annotations

import argparse
from collections import Counter
import ctypes
from pathlib import Path
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mica_asic import Asic  # noqa: E402
from mica_host import Host, channel_struct  # noqa: E402
from mica_hostport import HostPort  # noqa: E402
from mica_i960 import I960  # noqa: E402
from mica_i960_jx import JxPeripherals  # noqa: E402

PORTWARE_BASE = 0xFEF00000
DOWNLOADER = 0xFEFC6800     # the page the ASIC maps to program 0x4000
WINDOW_ORIGIN = 0x4000      # where the DSP sees it
DESCRIPTOR = 0xFEFC69F0
DATAPUMP_ENTRY = 0x0000
# C53 on-chip SARAM: data 0x0800..0x13FF with PMST.OVLY, the same words as
# program 0x4000..0x4BFF with PMST.RAM.
SARAM_DATA = 0x0800
PMST_OVLY_MPMC = 0x28
DOWNLOADER_COPY_SOURCE = 0x400C

# The datapump's frame-rate check at 0x80CD measures CPU cycles per serial
# frame and demands 4276..5704, centred on 4990.  A 40 MHz C53 at 8 kHz frames
# gives 5000, which is what identifies the part's clock from the firmware
# alone.  RINT is what the TDM frame raises; the vector is at 0x000A.
C53_CLOCK_HZ = 40_000_000
IRQ_RINT = 4
RINT_VECTOR = 0x000A
# The MICA serial port carries two packed DS0 samples per 16-bit frame, so
# idle is two 0xFF octets.
IDLE_OCTET = 0xFF

SEGMENTS = (
    (0x0000, "artifacts/mica-c53/mica-c53-program-0000.bin"),
    (0x4C00, "artifacts/mica-c53/mica-c53-program-4c00.bin"),
    (0x8000, "artifacts/mica-c53/mica-c53-program-8000.bin"),
)

IO_READ = ctypes.CFUNCTYPE(ctypes.c_uint16, ctypes.c_void_p, ctypes.c_uint16)
IO_WRITE = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_uint16, ctypes.c_uint16)

def build_i960(image: bytes) -> tuple[I960, JxPeripherals, Asic]:
    asic, jx = Asic(), JxPeripherals()
    cpu = I960()
    cpu.map(PORTWARE_BASE, image, writable=True)
    cpu.map(0x00000000, 0x10000)
    cpu.map(0xFE000000, 0x00F00000)
    cpu.set_device(
        lambda a, s: asic.read(a, s) if asic.covers(a)
        else (jx.read(a, s) if jx.covers(a) else 0),
        lambda a, s, d: asic.write(a, s, d) if asic.covers(a)
        else (jx.write(a, s, d) if jx.covers(a) else None),
    )
    cpu.reset(0xFEF2CF30)
    return cpu, jx, asic


def run_to_release(cpu: I960, jx: JxPeripherals, asic: Asic, limit: int) -> int:
    """Run the i960 until it releases the DSPs onto the downloader page.

    This is a real deadline, not a convenience.  The firmware reuses the
    memory holding the descriptor and the datapump payload later in its boot -
    0xFEFC69F0 reads zero by the time the scheduler settles - so the DSP has
    to do its download when the board does it, in the window between the
    release and that reuse.  Booting the i960 first and starting the DSP
    afterwards hands it an erased image.
    """
    executed = 0
    while executed < limit:
        executed += cpu.run(100_000)
        jx.advance(cpu.cycles)
        released = asic.reset_register & 0x07
        if released and (asic.window << 11) == DOWNLOADER:
            return executed
    return -1


def load_courier(project: str) -> type:
    """The C5x core from the sibling courier-emu project."""
    path = Path(project).resolve()
    sys.path.insert(0, str(path))
    from courier_emu.dsp import NativeC5x  # noqa: PLC0415
    return NativeC5x


def attach_dsp(cpu: I960, native_c5x: type, *, clock: int = C53_CLOCK_HZ,
               frame_clock: bool = True, run_cycles: int = 40_000_000,
               dsp_index: int = 0, asic: object | None = None,
               rx_pattern: bytes | None = None,
               ) -> tuple[object, HostPort]:
    """Build a C53 on the downloader page the ASIC is currently showing.

    The page is read through the i960's bus rather than from a file, so the
    two sides cannot disagree about what is in memory, and the host port is
    wired to that same bus.  The DSP is left at the window origin, ready to
    step.
    """
    page = bytes(cpu.read(DOWNLOADER + i, 1) for i in range(0x800))
    # GREG is how the datapump switches between the two modem channels a C53
    # carries: data 0x8000..0xFFFF is global when GREG is 0x80 and local when
    # it is 0, so the same address reaches two different memories.  Without
    # separate global storage both channels' contexts collapse onto one, and
    # only the last one written survives - which is why a single channel was
    # all that ever talked.
    # The part is a C53, not the Courier's C51.  The models differ in where
    # on-chip SARAM sits in program space when PMST.RAM is set: 0x2000 on a
    # C51, 0x4000 on a C53.  Built as a C51, the datapump's own code at
    # 0x2000..0x23FF vanishes under zeroed SARAM the moment it sets RAM, and
    # the 0xA6 engine setup that calls 0x218B slides through zeros into a
    # block wait - which is where every "crossed scheduler save" came from.
    core = native_c5x.from_program(0x0000, bytes(0x20), model="c53",
                                   separate_global_memory=True)
    core.set_mpmc_pin(1)
    core.reset()
    # On a C53, program 0x4000..0x4BFF is that same SARAM, and the downloader
    # sets PMST.RAM with its third instruction - so it has to run from SARAM,
    # not only from behind the ASIC window.  The datapump's segments skip
    # exactly this range.  Its prologue (`rpt #e2 / tblr *+` into data 0x080C)
    # is a copy of its own body into SARAM from program [ACC]; how the board's
    # window decode makes that source readable is not modelled.  The harness
    # installs the result instead - the page in SARAM - and points ACC at
    # 0x400C so the copy is onto itself.  SARAM is reachable from here only
    # through data space with OVLY set, and nothing in the API sets PMST, so
    # a stub does it: lacl #28 / samm @07 (OVLY|MP/MC) / lacc #400c.
    core.load_program(struct.pack("<4H", 0xB900 | PMST_OVLY_MPMC, 0x8807,
                                  0xBF80, DOWNLOADER_COPY_SOURCE),
                      WINDOW_ORIGIN)
    core.set_pc(WINDOW_ORIGIN)
    core.step(3)
    words = struct.unpack(f"<{len(page) // 2}H", page)
    for offset, word in enumerate(words):
        core.set_data(SARAM_DATA + offset, word)
    # The external copy is what the first three fetches see, before RAM is set.
    core.load_program(page, WINDOW_ORIGIN)
    # The window is an aperture, not the DSP's own RAM, so the core's shared
    # program/data window must not also claim this range.
    core.library.courier_c5x_set_shared_window(core.handle, 0xFFFF, 0x0000)

    # @50's low two bits are hard-wired identity on the real ASIC.  The
    # datapump multiplies them by 0x400 words, selecting channel pair 0/1,
    # 2/3 or 4/5 before GREG selects one member of that pair.
    # With the ASIC the port also carries the handshake lane at 0x5B, which
    # is what tells the datapump its mailbox has a message.
    port = HostPort(cpu, dsp_index=dsp_index, asic=asic)

    def on_read(_user: object, number: int) -> int:
        return port.read(number) if port.covers(number) else core.io(number)

    def on_write(_user: object, number: int, value: int) -> None:
        if port.covers(number):
            port.write(number, value)

    read_hook, write_hook = IO_READ(on_read), IO_WRITE(on_write)
    # The hooks have to outlive this call; the core is what keeps them.
    core.mica_io_hooks = (read_hook, write_hook)
    core.library.courier_c5x_set_io_hooks.argtypes = [
        ctypes.c_void_p, IO_READ, IO_WRITE, ctypes.c_void_p]
    core.library.courier_c5x_set_io_hooks.restype = None
    core.library.courier_c5x_set_io_hooks(core.handle, read_hook, write_hook, None)

    if frame_clock:
        # Set the period before arming the first frame deadline.
        core.configure_digital_pcm(True, clock_hz=clock)
        core.configure_line_frame_interrupt(IRQ_RINT, RINT_VECTOR)
        # An empty native RX queue already reads as G.711 idle.  Do not
        # pre-fill it: live peer audio must become visible on the next frame,
        # not sit behind an entire run's worth of queued 0xFF octets.
        if rx_pattern:
            octets = run_cycles // max(1, clock // 16000) + 0x4000
            repeats = (octets + len(rx_pattern) - 1) // len(rx_pattern)
            core.queue_g711_rx((rx_pattern * repeats)[:octets])

    core.set_pc(WINDOW_ORIGIN)
    return core, port


def run_downloader(core: object, cpu: I960, jx: JxPeripherals, *,
                   steps: int = 4_000_000, chunk: int = 2_000
                   ) -> tuple[int, int] | None:
    """Step both cores until the DSP leaves the window page.

    The i960 is still booting through this, and it will eventually reuse the
    memory the DSP is reading, so the two have to advance together.
    """
    executed = 0
    while executed < steps:
        core.step(chunk)
        executed += chunk
        cpu.run(chunk)
        jx.advance(cpu.cycles)
        pc = core.state()["pc"]
        if not (WINDOW_ORIGIN <= pc < WINDOW_ORIGIN + 0x400):
            return executed, pc
    return None


def run_downloaders(cores: list[object], cpu: I960, jx: JxPeripherals, *,
                    steps: int = 4_000_000, chunk: int = 2_000
                    ) -> tuple[int, list[int]] | None:
    """Run several released C53 downloaders concurrently with one i960.

    The DSPs are parallel devices: every slice advances every C53 by `chunk`
    cycles but advances the shared i960 only once.  Running three calls to
    `run_downloader` sequentially is incorrect because the i960 reuses the
    payload memory while the later DSPs would still be reading it.
    """
    executed = 0
    active = set(range(len(cores)))
    pcs = [core.state()["pc"] for core in cores]
    while executed < steps:
        for index, core in enumerate(cores):
            core.step(chunk)
            if index not in active:
                continue
            pc = core.state()["pc"]
            pcs[index] = pc
            if not (WINDOW_ORIGIN <= pc < WINDOW_ORIGIN + 0x400):
                active.remove(index)
        executed += chunk
        cpu.run(chunk)
        jx.advance(cpu.cycles)
        if not active:
            return executed, pcs
    return None


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", type=Path, default=Path("mica-portware-map.bin"))
    parser.add_argument("--courier-emu", default="../courier-emu")
    parser.add_argument("--steps", type=int, default=4_000_000)
    parser.add_argument("--chunk", type=int, default=2_000)
    parser.add_argument(
        "--run-after", type=int, default=40_000_000,
        help="cycles to run the datapump once the download is done",
    )
    parser.add_argument(
        "--clock", type=int, default=C53_CLOCK_HZ,
        help="C53 CPU clock; the frame period is this divided by 8000",
    )
    parser.add_argument(
        "--dsp-index", type=int, choices=range(3), default=0,
        help="physical DSP identity exposed in host-port status bits 0..1",
    )
    parser.add_argument(
        "--all-dsps", action="store_true",
        help="run all three physical C53s concurrently (channels 0..5)",
    )
    parser.add_argument(
        "--no-frame-clock", action="store_true",
        help="leave the serial port unclocked, as before",
    )
    parser.add_argument(
        "--no-host", action="store_true",
        help="leave the i960 channels idle instead of starting them",
    )
    parser.add_argument(
        "--start-after", type=int, default=1_000_000,
        help="cycles to let the datapump announce itself before the host "
             "starts the channels; a start posted into the same mailbox page "
             "before that is overwritten and the channel stays idle",
    )
    args = parser.parse_args()

    try:
        native_c5x = load_courier(args.courier_emu)
    except ImportError as error:
        parser.error(f"cannot import courier_emu.dsp from {args.courier_emu}: "
                     f"{error}")

    image = args.map.read_bytes()
    cpu, jx, asic = build_i960(image)
    executed = run_to_release(cpu, jx, asic, 30_000_000)
    if executed < 0:
        print("; the i960 never released the DSPs onto the downloader page")
        return 1
    print(f"; i960 released the DSPs after {executed} instructions, "
          f"window {asic.window << 11:#010x}")

    dsp_indices = range(3) if args.all_dsps else (args.dsp_index,)
    attached = [attach_dsp(
        cpu, native_c5x, clock=args.clock,
        frame_clock=not args.no_frame_clock, run_cycles=args.run_after,
        dsp_index=index, asic=asic) for index in dsp_indices]
    cores = [item[0] for item in attached]
    ports = [item[1] for item in attached]
    try:
        if not args.no_frame_clock:
            print(f"; frame clock {args.clock} Hz, "
                  f"{args.clock // 8000} cycles per 8 kHz frame")

        descriptor = [cpu.read(DESCRIPTOR + i * 2, 2) for i in range(8)]
        print("; descriptor at {:#010x}: {}".format(
            DESCRIPTOR, " ".join(f"{word:04x}" for word in descriptor)))

        handoff = run_downloaders(cores, cpu, jx,
                                  steps=args.steps, chunk=args.chunk)

        if handoff:
            pcs = " ".join(f"DSP{i}={pc:#06x}"
                           for i, pc in zip(dsp_indices, handoff[1]))
            print(f"; downloaders finished after ~{handoff[0]} cycles; {pcs}")
        else:
            pcs = " ".join(f"DSP{i}={core.state()['pc']:#06x}"
                           for i, core in zip(dsp_indices, cores))
            print(f"; still in the downloader: {pcs}")
        for index, port in zip(dsp_indices, ports):
            print(f"; DSP {index} page reg {port.page:#06x}")
            for line in port.summary():
                print(f";   {line}")

        # Did the datapump arrive intact?  Check at the handoff, before the
        # datapump has had a chance to write over its own program space.
        print("; program memory against the extracted segments:")
        for index, core in zip(dsp_indices, cores):
            total = matched_total = 0
            for origin, path in SEGMENTS:
                blob = Path(path).read_bytes()
                words = [int.from_bytes(blob[i:i + 2], "little")
                         for i in range(0, len(blob), 2)]
                matched = sum(1 for i, word in enumerate(words)
                              if core.program(origin + i) == word)
                total += len(words)
                matched_total += matched
            print(f";   DSP {index}: {matched_total}/{total} words overall")

        # Now let the datapump run, with the i960 alongside it.  The host
        # waits: the datapump posts a one-word message on each of its
        # channels at about 74000 cycles and a two-word one at about 628000,
        # both into the same 0x80-byte page the host posts into, so a
        # START_CHANNEL sent at once is overwritten and that channel never
        # leaves the idle handler.  Starting after the announcements brings
        # all six channels up on the first try.
        host = None if args.no_host else Host(cpu)
        pending_starts = set() if host is None else set(range(6))

        for port in ports:
            port.transfers.clear()
        seen = [Counter() for _ in cores]
        for index in range(args.run_after // args.chunk):
            for core in cores:
                core.step(args.chunk)
            cpu.run(args.chunk)
            jx.advance(cpu.cycles)
            for samples, core in zip(seen, cores):
                samples[core.state()["pc"]] += 1
            if host is not None and index * args.chunk >= args.start_after:
                started = []
                for channel in tuple(sorted(pending_starts)):
                    if host.start_channel(channel):
                        pending_starts.remove(channel)
                        started.append(channel)
                if started:
                    print(f"; host started channels {started} at "
                          f"{index * args.chunk} cycles")
                if not pending_starts:
                    host = None

        if pending_starts:
            print(f"; host could not start channels {sorted(pending_starts)}: "
                  "their DSP-facing mailboxes stayed occupied")

        print(f"; datapumps after {args.run_after} further cycles:")
        # 0x80E5 dominating is the datapump idling between frames, not a
        # stall: the frame-rate check waits a whole frame per iteration, and
        # the runtime loop waits on RINT the same way.
        print("; sampled datapump addresses:")
        for index, core, samples in zip(dsp_indices, cores, seen):
            common = " ".join(f"{address:#06x}:{count}"
                              for address, count in samples.most_common(4))
            print(f";   DSP {index} pc {core.state()['pc']:#06x}  {common}")

        print("; host-port traffic after the download:")
        for index, port in zip(dsp_indices, ports):
            targets: Counter[tuple[str, int]] = Counter()
            for kind, address, _count in port.transfers:
                targets[(kind, address)] += 1
            for (kind, address), count in targets.most_common(8):
                print(f";   DSP {index} {kind:<5} {address:#010x}  x{count}")
            mailbox_targets = [
                ((kind, address), count)
                for (kind, address), count in targets.items()
                if 0xFEFFE800 <= address < 0xFEFFFF80
            ]
            if mailbox_targets:
                detail = " ".join(
                    f"{kind}@{address:#010x}:x{count}"
                    for (kind, address), count in sorted(mailbox_targets)
                )
                print(f";     mailbox set: {detail}")

        print("; channel state handlers "
              "(0xfef345b0 idle, 0xfef34870 started):")
        for channel in range(6):
            block = channel_struct(channel)
            status = cpu.read(block + 0x102, 4)
            print(f";   {channel}  handler {cpu.read(block + 0x10, 4):#010x}"
                  f"   DSP status block {status:#010x}"
                  f"  invalid-flag {cpu.read(status + 0x29, 1):#04x}")

        print("; the i960's per-channel datapump queues:")
        for channel in range(6):
            block = channel_struct(channel)
            transmit, receive = cpu.read(block + 0x3C0), cpu.read(block + 0x3C4)
            print(f";   {channel}  tx {transmit:#010x} header "
                  f"{cpu.read(transmit, 2):#06x}   rx {receive:#010x} header "
                  f"{cpu.read(receive, 2):#06x}")
    finally:
        for core in cores:
            core.close()
        cpu.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
