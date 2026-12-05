#!/usr/bin/env python3
"""An AT command terminal for the emulated MICA module.

The Portware carries its own modem console - the one IOS exposes as
`modem at-mode` - and it is reachable from here.  Boot the i960, act as the
host long enough to bring a channel out of idle, and the channel's terminal
session is already running its line editor.  From then on it is two ring
buffers in the Portware's own memory:

    0xFEF00000 + n*0x800    host -> module, what you type
    0xFEF03000 + n*0x800    module -> host, what it says

Each ring is a 16-bit write index at +0, a 16-bit read index at +2, and 1024
bytes of data at +4; both indices wrap at 0x400.  The producer advances the
index at +0, the consumer the one at +2, and the firmware's own two accessors
fix the layout: the character output routine at 0xFEF49A10 writes through the
session's +0x14 pointer using the index at +0, and the input routine at
0xFEF49990 reads through +0x18 using the index at +2.

The session object itself is embedded in the channel structure at +0x1E0 - its
constructor at 0xFEF4B9E0 stores the line-editor state 0xFEF4B530 there, the
line buffer pointer at +0x1F0, and the two ring pointers sit at +0x1F4 and
+0x1F8.  This module reads those pointers out of the running machine rather
than assuming the addresses above, so a channel that is laid out differently
still works.

The module echoes what you type and handles its own backspace, so the terminal
puts the tty in cbreak mode and sends each keystroke through.  Nothing here
interprets AT commands: every reply comes from the firmware.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from pathlib import Path
import select
import sys
import termios
import tty

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mica_asic import Asic  # noqa: E402
from mica_host import (  # noqa: E402
    DSP_DIAL_MESSAGE, Host, channel_struct,
)
from mica_i960_jx import JxPeripherals  # noqa: E402
from mica_i960 import I960, STOP_NAMES  # noqa: E402
from mica_link import (  # noqa: E402
    attach_dsp, load_courier, run_downloaders, run_to_release,
)

PORTWARE_BASE = 0xFEF00000
ENTRY = 0xFEF2CF30
LOW_RAM = (0x00000000, 0x00010000)
BOARD_RAM = (0xFE000000, 0x00400000)
STACK = 0xFE100000

# Where the session keeps its two rings, inside the channel structure.
SESSION_STATE = 0x1E0       # the line editor, 0xFEF4B530 once it is running
SESSION_OUT_RING = 0x1F4    # module -> host
SESSION_IN_RING = 0x1F8     # host -> module
LINE_EDITOR = 0xFEF4B530

RING_DATA = 4
RING_MASK = 0x3FF

# The channel is idle until the host starts it, and the host cannot start it
# until the Portware has finished booting.  Both numbers are instruction
# counts, and both are generous: booting settles well before the first.
BOOT_INSTRUCTIONS = 20_000_000
SETTLE_INSTRUCTIONS = 5_000_000
# The datapump announces itself on its channels' mailboxes shortly after it
# starts running - a one-word message at about 74000 cycles and a two-word one
# at about 628000, both of which the module consumes.  Let those complete
# before IOS enters AT mode so startup traffic is deterministic.
ANNOUNCE_INSTRUCTIONS = 1_000_000
SLICE = 200_000
# The Jx timers' input clock.  The firmware programs both timers to divide by
# eight and counts 0x2625A0 = 2,500,000 ticks to the second (TCR1's start
# value, and the multiplier its call timers scale seconds by), so the timer
# input is 20 MHz: the i960JD's bus clock, half its core clock.
TIMER_INPUT_HZ = 8 * 0x2625A0
# With a DSP attached the two cores have to advance together, and the slice
# becomes the interleave: one i960 instruction to one C53 cycle, which is
# what mica_link.py uses.  It is small because the mailbox handshake between
# them only makes sense at a granularity finer than a reply.
LINK_SLICE = 2_000
# The i960 must be caught at the moment it releases the DSPs onto the
# downloader page: the firmware reuses that memory later in its boot, so a
# DSP started afterwards is handed an erased image.
RELEASE_LIMIT = 30_000_000
# After the dial sequence, long enough for the channel to work through call
# setup and for anything it says about it to reach the module -> host queue.
DIAL_INSTRUCTIONS = 5_000_000
# How finely to sample while dialing.  The datapump consumes a message from
# the page as soon as it sees it, so a sample coarser than the handshake will
# miss one; this is the mica_link.py interleave, for the same reason.
DIAL_SAMPLE = 20_000
# How long to let the channel act on 0x2A before sending the digits.  A 0x29
# in the same message as 0x2A comes back NAK'd, so the two are separate
# messages here, as they are two separate calls in the IOS driver.
DIAL_SETUP_INSTRUCTIONS = 1_000_000


@dataclass
class DialCapture:
    """What a dial did, as samples rather than a conclusion.

    `timeline` holds one entry per observed change, `replies` whatever the
    module put on its host queues and when.  `dsp_messages` is the only
    interpretation, and a narrow one: the entries whose first body word is
    the dial message the handler at 0xFEF34E90 builds.
    """

    channel: int
    digits: str
    timeline: list = field(default_factory=list)
    replies: list = field(default_factory=list)
    dialled_at: int | None = None

    @property
    def dsp_messages(self) -> list:
        return [(at, entry) for at, entry in self.timeline
                if entry["words"] and entry["words"][0] == DSP_DIAL_MESSAGE]


class Ring:
    """One of the session's two byte rings, as the firmware uses it."""

    def __init__(self, cpu: I960, base: int) -> None:
        self.cpu, self.base = cpu, base

    @property
    def write_index(self) -> int:
        return self.cpu.read(self.base, 2)

    @property
    def read_index(self) -> int:
        return self.cpu.read(self.base + 2, 2)

    def put(self, data: bytes) -> None:
        """Produce into the ring, as the host does on the input side."""
        index = self.write_index
        for byte in data:
            self.cpu.write(self.base + RING_DATA + index, byte, 1)
            index = (index + 1) & RING_MASK
        self.cpu.write(self.base, index, 2)

    def take(self) -> bytes:
        """Consume everything the module has produced on the output side."""
        head, tail = self.write_index, self.read_index
        out = bytearray()
        while tail != head:
            out.append(self.cpu.read(self.base + RING_DATA + tail, 1))
            tail = (tail + 1) & RING_MASK
        self.cpu.write(self.base + 2, tail, 2)
        return bytes(out)


class Module:
    """A booted Portware with its firmware AT terminal attached."""

    def __init__(self, image: bytes, *, base: int = PORTWARE_BASE,
                 courier: str | None = None, clock: int = 40_000_000,
                 all_dsps: bool = False,
                 rx_pattern: bytes | None = None) -> None:
        self.cpu = I960()
        self.cpu.map(base, image)
        self.cpu.map(*LOW_RAM)
        self.cpu.map(*BOARD_RAM)
        self.asic, self.jx = Asic(), JxPeripherals()
        self.cpu.set_device(self._device_read, self._device_write)
        self.cpu.reset(ENTRY)
        self.cpu.set_reg(I960.FP, STACK)
        self.cpu.set_reg(I960.SP, STACK + 64)
        self.host = Host(self.cpu)
        self.executed = 0
        # The linked C53, when one is asked for.  It cannot be built yet: it
        # starts from the downloader page the ASIC only shows once the i960
        # has booted far enough to release it.
        self.native_c5x = load_courier(courier) if courier else None
        self.clock = clock
        self.all_dsps = all_dsps
        self.rx_pattern = rx_pattern
        self.core: object | None = None
        self.port: object | None = None
        self.cores: list[object] = []
        self.ports: list[object] = []
        # (i960 timer cycle, C53 cycle) when the C53 was linked; see run().
        self._timer_link: tuple[int, int] | None = None

    def close(self) -> None:
        for core in self.cores:
            core.close()
        self.cores.clear()
        self.ports.clear()
        self.core = None
        self.port = None
        self.cpu.close()

    def __enter__(self) -> "Module":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def _device_read(self, address: int, size: int) -> int:
        if self.asic.covers(address):
            return self.asic.read(address, size)
        if self.jx.covers(address):
            return self.jx.read(address, size)
        return 0

    def _device_write(self, address: int, size: int, data: int) -> None:
        if self.asic.covers(address):
            self.asic.write(address, size, data)
        elif self.jx.covers(address):
            self.jx.write(address, size, data)

    def run(self, instructions: int, drain: "Ring | None" = None,
            sink: object = None) -> None:
        """Run the module on, keeping its timers in step.

        The output ring holds 1024 bytes and the firmware does not wait for a
        reader, so a long reply - the configuration dump is about 1100 - is
        lost unless it is taken while it is being written.  Passing the screen
        ring drains it once a slice, which is far more often than the firmware
        can fill it.
        """
        slice_size = LINK_SLICE if self.core is not None else SLICE
        target = self.executed + instructions
        while self.executed < target:
            for core in self.cores:
                core.step(slice_size)
            self.executed += self.cpu.run(slice_size)
            self.jx.advance(self._timer_cycle())
            if drain is not None:
                data = drain.take()
                if data and sink is not None:
                    sink(data)
            if self.cpu.stop_reason:
                raise RuntimeError(
                    f"the i960 stopped: {STOP_NAMES.get(self.cpu.stop_reason)}"
                    f" at {self.cpu.ip:#010x} {self.cpu.last_error()}")

    def _timer_cycle(self) -> int:
        """Where the Jx timers' input clock has got to, in its own cycles.

        Alone, the i960 is its own clock.  Once the C53 is linked the audio
        is the clock: the C53's cycles are exact against the 8 kHz frames it
        produces, while the i960 is stepped by instructions alongside it at
        whatever cycles each one costs - about 3.9 per instruction against
        the C53's 2.1, so its core ran 1.8 times fast against the audio, and
        feeding the timers core cycles (twice the bus clock) doubled that.  A
        60 s call timer expired 16.6 s into the call.  From the link on, the
        timers follow the C53's cycles converted to their 20 MHz input.
        """
        if self.core is None:
            return self.cpu.cycles
        dsp = self.core.state()["cycles"]
        if self._timer_link is None:
            self._timer_link = (self.cpu.cycles, dsp)
        start, dsp_start = self._timer_link
        return start + (dsp - dsp_start) * TIMER_INPUT_HZ // self.clock

    def boot(self) -> int:
        """Boot, then ask the firmware to attach its AT-mode terminals.

        IOS command 0x2B is the real terminal-entry path.  The old harness
        injected datapump command 0xA4 into every channel merely because it
        happened to construct the same line editor.  That also moved the
        reported call state from 0 to 5, making ATD and ATA return ERROR and
        preventing the call transition needed for a DSP status publication.
        """
        if self.native_c5x is not None:
            self.executed += self._bring_up_dsp()
            self.run(ANNOUNCE_INSTRUCTIONS)
        self.run(max(0, BOOT_INSTRUCTIONS - self.executed))
        started = self.host.enter_at_mode_all()
        self.run(SETTLE_INSTRUCTIONS)
        return started

    def dial(self, channel: int, number: str, *, signaling: int = 0,
             tone_detect: int = 0,
             instructions: int = DIAL_INSTRUCTIONS,
             setup: int = DIAL_SETUP_INSTRUCTIONS,
             sample: int = DIAL_SAMPLE) -> "DialCapture":
        """Place a call the way the IOS driver does, and watch what happens.

        This is the other way into call setup, beside typing ATD at the
        terminal.  The IOS driver configures the channel with options 0x23,
        0x24 and 0x01, issues 0x2A to take it out of idle, and then sends
        0x29 with one 16-bit word per digit.  `Host.dial_sequence` writes
        exactly that, as one message.

        While it runs, the channel's state handler, the message builder's
        accumulator at `channel + 0x2B4` and the DSP page that builder posts
        through are sampled every `sample` instructions, and every change is
        recorded.  The host queues are drained each sample too, so a reply is
        timed rather than merely collected at the end.
        """
        if not self.host.configure_call(channel, signaling=signaling,
                                        tone_detect=tone_detect):
            raise RuntimeError(
                f"channel {channel}'s host queue still held an unconsumed "
                f"message; the module has not drained the last one")
        capture = DialCapture(channel=channel, digits=number)
        block = channel_struct(channel)
        previous: tuple | None = None
        elapsed = 0
        dialled = False
        while elapsed < instructions:
            step = min(sample, instructions - elapsed)
            self.run(step)
            elapsed += step
            if not dialled and elapsed >= setup:
                # 0x29 goes in its own message, after the channel has had
                # time to act on 0x2A.  Sent in the same breath it is NAK'd.
                if self.host.dial(channel, number):
                    dialled = True
                    capture.dialled_at = elapsed
            queue = self.host.dsp_queue(channel)
            handler = self.cpu.read(block + 0x10)
            # Trailing zeros are not part of what changed; a page keeps what
            # was last written to it, so compare only as far as the body goes.
            body = tuple(queue["words"])
            while body and body[-1] == 0:
                body = body[:-1]
            current = (handler, queue["fill"], queue["header"], body)
            if current != previous:
                capture.timeline.append((elapsed, {
                    "handler": handler,
                    "fill": queue["fill"],
                    "header": queue["header"],
                    "words": list(body),
                }))
                previous = current
            for message in self.host.drain():
                capture.replies.append((elapsed, message))
        return capture

    def _bring_up_dsp(self) -> int:
        """Run to the DSP release, attach a C53, and let it download.

        This is the mica_link.py sequence, done before the terminal exists:
        the i960 points its window at the downloader page and releases the
        DSPs, the C53 runs the downloader from program 0x4000, pulls the
        datapump across the host port and branches into it.
        """
        executed = run_to_release(self.cpu, self.jx, self.asic, RELEASE_LIMIT)
        if executed < 0:
            raise RuntimeError(
                "the i960 never released the DSPs onto the downloader page")
        indices = range(3) if self.all_dsps else (0,)
        attached = [attach_dsp(
            self.cpu, self.native_c5x, clock=self.clock,
            run_cycles=BOOT_INSTRUCTIONS, dsp_index=index, asic=self.asic,
            rx_pattern=self.rx_pattern)
            for index in indices]
        self.cores = [item[0] for item in attached]
        self.ports = [item[1] for item in attached]
        self.core, self.port = self.cores[0], self.ports[0]
        handoff = run_downloaders(self.cores, self.cpu, self.jx,
                                  chunk=LINK_SLICE)
        if handoff is None:
            raise RuntimeError("the downloader never left the window page")
        cycles, _pc = handoff
        return executed + cycles

    # -- the terminal ------------------------------------------------------
    def session_state(self, channel: int) -> int:
        return self.cpu.read(channel_struct(channel) + SESSION_STATE)

    def terminal(self, channel: int) -> tuple[Ring, Ring]:
        """The channel's (input, output) rings, from its session object."""
        block = channel_struct(channel)
        return (Ring(self.cpu, self.cpu.read(block + SESSION_IN_RING)),
                Ring(self.cpu, self.cpu.read(block + SESSION_OUT_RING)))


def converse(module: Module, channel: int, lines: list[str],
             *, per_line: int) -> bytes:
    """Send each line and collect what comes back, for scripted use."""
    keyboard, screen = module.terminal(channel)
    transcript = bytearray(screen.take())
    for line in lines:
        keyboard.put(line.encode() + b"\r")
        module.run(per_line, drain=screen, sink=transcript.extend)
    return bytes(transcript)


def interact(module: Module, channel: int, *, per_poll: int) -> None:
    """A live terminal: keystrokes in, whatever the module says out."""
    keyboard, screen = module.terminal(channel)
    stdin = sys.stdin.fileno()
    interactive = sys.stdin.isatty()
    saved = termios.tcgetattr(stdin) if interactive else None

    def write(data: bytes) -> None:
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()

    if interactive:
        tty.setcbreak(stdin)
    try:
        while True:
            if select.select([stdin], [], [], 0)[0]:
                data = sys.stdin.buffer.raw.read(1)
                if not data:                    # end of a piped script
                    module.run(per_poll * 10, drain=screen, sink=write)
                    break
                if interactive and data in (b"\x1d", b"\x04"):
                    break                       # ^] or ^D leaves
                if data == b"\n":
                    data = b"\r"                # the module wants a CR
                keyboard.put(data)
            module.run(per_poll, drain=screen, sink=write)
    except KeyboardInterrupt:
        pass
    finally:
        if saved is not None:
            termios.tcsetattr(stdin, termios.TCSADRAIN, saved)
        remaining = screen.take()
        if remaining:
            write(remaining)
        print()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--map", type=Path, default=Path("mica-portware-map.bin"),
        help="the reconstructed Portware address space")
    parser.add_argument(
        "--channel", type=int, default=0, choices=range(6),
        help="which of the six modem channels to talk to")
    parser.add_argument(
        "--command", action="append", default=[], metavar="AT...",
        help="send this command and print the reply; repeatable, and the "
             "terminal does not go interactive when it is given")
    parser.add_argument(
        "--dial", metavar="DIGITS",
        help="place a call on the host queue before anything else: the IOS "
             "driver's own options, 0x2A, then 0x29 with these digits")
    parser.add_argument(
        "--dial-run", type=int, default=DIAL_INSTRUCTIONS, metavar="N",
        help="instructions to run while watching the dial")
    parser.add_argument(
        "--dial-sample", type=int, default=DIAL_SAMPLE, metavar="N",
        help="instructions between samples while dialing")
    parser.add_argument(
        "--dial-setup", type=int, default=DIAL_SETUP_INSTRUCTIONS,
        metavar="N",
        help="instructions to let the channel act on 0x2A before the digits")
    parser.add_argument(
        "--per-command", type=int, default=2_000_000, metavar="N",
        help="instructions to run after each scripted command")
    parser.add_argument(
        "--per-poll", type=int, default=200_000, metavar="N",
        help="instructions to run between keyboard polls")
    parser.add_argument(
        "--link", action="store_true",
        help="run a C53 alongside the i960, as mica_link.py does, so the "
             "channel has a real datapump behind it")
    parser.add_argument(
        "--all-dsps", action="store_true",
        help="run all three C53s; implies --link and covers all six channels")
    parser.add_argument(
        "--courier-emu", default="../courier-emu", metavar="PATH",
        help="where the C5x core lives, for --link")
    parser.add_argument(
        "--clock", type=int, default=40_000_000, metavar="HZ",
        help="the C53's CPU clock, for --link")
    args = parser.parse_args()

    if not args.map.exists():
        print(f"{args.map} is not there; regenerate it with pw_extract.py",
              file=sys.stderr)
        return 1

    try:
        module = Module(args.map.read_bytes(),
                        courier=args.courier_emu
                        if args.link or args.all_dsps else None,
                        clock=args.clock, all_dsps=args.all_dsps)
    except ImportError as error:
        print(f"cannot import the C5x core from {args.courier_emu}: {error}",
              file=sys.stderr)
        return 1

    with module:
        started = module.boot()
        if module.core is not None:
            pcs = ", ".join(f"DSP{i} {core.state()['pc']:#06x}"
                            for i, core in enumerate(module.cores))
            print(f"; datapump running at {pcs}", file=sys.stderr)
        state = module.session_state(args.channel)
        keyboard, screen = module.terminal(args.channel)
        print(f"; entered AT mode on {started} channels; "
              f"channel {args.channel} session "
              f"{state:#010x}"
              f"{'' if state == LINE_EDITOR else ' (not the line editor)'}",
              file=sys.stderr)
        print(f"; keyboard {keyboard.base:#010x}  screen {screen.base:#010x}",
              file=sys.stderr)

        if args.dial:
            before = module.host.channel_state(args.channel)["handler"]
            capture = module.dial(args.channel, args.dial,
                                  instructions=args.dial_run,
                                  setup=args.dial_setup,
                                  sample=args.dial_sample)
            after = module.host.channel_state(args.channel)["handler"]
            print(f"; dialled {args.dial} on channel {args.channel}; "
                  f"handler {before:#010x} -> {after:#010x}"
                  f"{'' if before != after else ' (unchanged)'}",
                  file=sys.stderr)
            for at, entry in capture.timeline:
                body = " ".join(f"{word:04x}" for word in entry["words"])
                print(f"; {at:>9}  handler {entry['handler']:#010x}  "
                      f"fill {entry['fill']:>2}  [{entry['header']:#06x}] "
                      f"{body}", file=sys.stderr)
            print(f"; digits sent at {capture.dialled_at}", file=sys.stderr)
            for at, reply in capture.replies:
                print(f"; {at:>9}  reply {reply}", file=sys.stderr)
            found = capture.dsp_messages
            print(f"; message {DSP_DIAL_MESSAGE:#04x} on the DSP page: "
                  f"{len(found)} time(s)"
                  + ("" if found else " - the dial handler's message was "
                                      "never seen on the page"),
                  file=sys.stderr)

        if args.command:
            sys.stdout.buffer.write(
                converse(module, args.channel, args.command,
                         per_line=args.per_command))
            sys.stdout.buffer.flush()
            return 0

        print("; type AT commands; ^] or ^D to leave", file=sys.stderr)
        interact(module, args.channel, per_poll=args.per_poll)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
