#!/usr/bin/env python3
"""A stub for the IOS side of the MICA module.

The Portware boots into its scheduler and then idles, because its six channels
have nothing to do until the host configures them.  This is the smallest thing
that can be that host: it owns the shared mailbox pages, posts command
messages into them and collects whatever the module sends back.

Everything here was established by running the firmware.  The shared region is
the one the boot code marks out with LMADR1/LMMR1 - 0xFEFF0000 upward, held
non-cacheable because another bus master writes it - and watching which
addresses the idle loop reads leads straight to six mailboxes, one per
channel.

Per channel n, from the pointers the firmware itself stores at 0x334 and 0x338
of each channel structure:

    0xFEFFE800 + n*0x400 + 0x00     0x80 bytes, written toward the DSP
    0xFEFFE800 + n*0x400 + 0x80     0x80 bytes, written by the DSP

The directions are not a reading of the layout, they are what the datapump's
bus traffic does: it polls +0x00 and answers into +0x80.  Which means this
class, which posts into +0x80, is standing where a datapump stands rather
than where IOS stands.  That is a known problem, not a settled design.

What is established about a mailbox is small: the first word is a header,
nonzero means there is something there, and the consumer zeroes it when it
has taken the message.  Both sides do that, on both halves, and it is the
only part this class relies on.

What is NOT established is what else the header says.  Toward the module it
has been accepted as a plain word count.  Coming back it is 0x0101 on every
message so far - a low byte that matches the number of words that look
occupied, and a high byte of unknown meaning.  Reading the whole word as a
count made every reply look malformed and silently dropped it, so this class
now copies mailboxes verbatim and leaves the meaning to whoever is reading
the captures.

The command vocabulary below was read out of the firmware's jump table and
still holds, but it describes what the module does with a word, not what a
host is entitled to send.  Treat it as notes.

Opcodes 0x81..0xB5 index the jump table at 0xFEF3837C.  Most of its entries
are the default arm, which hands the whole word to the channel's own state
handler at offset 0x10 of the channel structure - so the command set is not
the table, it is whatever the channel is currently prepared to accept, and it
changes as the channel changes state.

START_CHANNEL is the one that gets a channel out of idle; see its comment.
"""

from __future__ import annotations

from dataclasses import dataclass, field

SHARED_BASE = 0xFEFFE800
CHANNEL_STRIDE = 0x400
CHANNEL_COUNT = 6
TO_HOST = 0x00
TO_MODULE = 0x80
MAILBOX_BYTES = 0x80
# A mailbox is a header word followed by the rest of the 0x80 bytes, so 63
# words of body will physically fit. That is a property of the memory, not a
# reading of the protocol: the firmware's own 62-word check is something it
# applies to the direction it consumes, and it is not ours to apply to the
# direction it produces.
MAILBOX_WORDS = MAILBOX_BYTES // 2 - 1

# The channel structures the mailboxes belong to, for inspection.
CHANNEL_STRUCT_BASE = 0xFEFC0BD0
CHANNEL_STRUCT_STRIDE = 0x3D4

# Where the firmware's message builder accumulates what it will send to the
# datapump.  The dial handler at 0xFEF34E90 calls the builder at 0xFEF31F90
# with the descriptor address `channel + 0x2B4`:
#
#     f34eb8: lda 0x8a,g0 / addo r4,2,g1 / lda 0x2b4(r6),g2 / call 0xf31f90
#
# and the builder reads its state out of that descriptor:
#
#     f32020: ldob (r4),r5         words already accumulated
#     f32024: addo r5,r9,g4
#     f3202c: cmpoble g4,62        room for this message?
#     f32034: ld   0x80(r4),g1     the page it posts through
#
# `0x2B4 + 0x80` is `0x334`, which channel init fills with
# `0xFEFFE800 + channel*0x400` - the half of the DSP page the datapump polls.
# So a message built here is bound for the datapump, and it becomes visible
# in the same place `collect` looks.  Channel init clears the accumulator
# byte explicitly (`stob g14,0x2b4(r6)`), which is what makes it a counter
# rather than a coincidence.
DSP_BUILDER_FILL = 0x2B4
DSP_BUILDER_PAGE = 0x334
# What the dial handler builds: message 0x8A, whose body is the digit count
# followed by one translated digit per word, so ndigits + 2 words in all.
DSP_DIAL_MESSAGE = 0x8A

# The module's other pair of queues, and the reason the pages above are the
# wrong place for a host to stand.  Channel init at 0xFEF39C34 builds them:
#
#     f39c34: shlo 11,r7,g5              channel << 11
#     f39c38: lda  0xfef00404(g5),g4 / st g4,0x3c4(r6)
#     f39c44: lda  0xfef03404(g5),g5 / st g5,0x3c0(r6)
#     f39c50: ld   0x3c4(r6),g4 / stos g14,(g4)      clear the first word
#     f39c58: ld   0x3c0(r6),g4 / stos g14,(g4)      clear the first word
#
# Same header-first convention as the pages at 0xFEFFE800, and initialised the
# same way - the firmware clears one 16-bit word of each.  These live in the
# i960's own RAM rather than the page the datapump polls, and nothing in this
# project has ever drained them.  The rx array runs 0xFEF00404..0xFEF03404 and
# the tx array starts exactly where it ends, which is six channels at 0x800
# apart and is the check that the stride is right.
HOST_RX_BASE = 0xFEF00404       # +0x3C4 of the channel structure
HOST_TX_BASE = 0xFEF03404       # +0x3C0 of the channel structure
HOST_QUEUE_STRIDE = 0x800
# 0x800 is the spacing between channels and NOT the size of a message body:
# reading that far turns up the Portware banner strings and the configuration
# tables, so the region is shared with unrelated data and the queue's real
# extent is unknown. `drain` therefore copies a window and says so, rather
# than pretending the stride is a length.
HOST_QUEUE_WINDOW = 12

# The populated entries of the host command table at 0xFEF3837C.  The names
# are descriptions of what the handler does, not names from the firmware -
# there are no symbols in this image.
# Opcode 0xA4 is not in the jump table. It falls through the default arm to
# the idle channel handler at 0xFEF345B0, which is the only value that handler
# tests for above 0x80 - every other code it recognises is an internal event
# number below 0x30, which no host command can carry because those have bit 7
# clear and would end the message.
#
# Its handler at 0xFEF347A0 starts the channel's state machine and arms a
# timer through 0xFEF2D9D0 with the callback at 0xFEF30840. Observably, the
# channel's state handler moves from 0xFEF345B0 to 0xFEF34870, the module
# state word at 0xFEF55588 goes from 1 to 3, and the channel begins a
# conversation with its datapump.
START_CHANNEL = 0xA4

# The populated entries of the host command table at 0xFEF3837C.  The
# descriptions are of what each handler does - there are no symbols in this
# image, so these are not the firmware's names.
COMMANDS = {
    0x81: "set the DSP status word at 0x0F8 from the next message word",
    0x85: "unpack the parameter byte into the channel options at 0x0EA..0x0F4",
    0x86: "raise bit 4 of the channel state at 0x28C, then service the channel",
    0x91: "trace or report request",
    0xAE: "load 32 configuration words into 0xFEF55540",
    0xB3: "set the per-channel byte at 0x10A and shift the histories at 0x138",
    0xB4: "emit a trace record",
    0xB5: "call the handler at 0xFEF39DB0 with the parameter",
    START_CHANNEL: "start the channel (not in the table; see START_CHANNEL)",
}


# The host queue's own command set, which is NOT the one above.
#
# The consumer at 0xF38960 dispatches a word from the rx queue like this:
#
#     f38964: and  r7,0xff,g4          opcode = word & 0xff
#     f3896c: bbs  7,g1,0xf390ac       bit 7 SET is the error path
#     f3897c: subo 7,g4,g4             index = opcode - 7
#     f38984: cmpobg g4,0x77,default   valid through 0x7E
#     f38988: ld 0xfef38994[g4*4],g4 / bx (g4)
#
# So on this transport a command's bit 7 must be CLEAR, and the opcode space
# is 0x07..0x7E - the exact inverse of the DSP page, where every command has
# bit 7 set. That is why sending START_CHANNEL (0xA4) here does nothing: it
# has bit 7 set and goes straight to the error arm.
#
# Of the 120 table entries, 108 are the default arm. These twelve are real.
# The addresses are the handlers; what each one does has not been read yet,
# so there are no names here to mistake for findings.
HOST_QUEUE_COMMANDS = {
    0x07: 0xFEF38D50,   # sub-dispatches on the parameter byte, up to 0x4A
    0x08: 0xFEF38C0C,   # consumes a further 32-bit word from the body
    0x10: 0xFEF38B84,
    0x11: 0xFEF38BD8,
    0x12: 0xFEF38C58,
    0x13: 0xFEF38BC8,
    0x14: 0xFEF38BA4,
    0x26: 0xFEF38D00,
    0x27: 0xFEF38FEC,
    0x28: 0xFEF38C44,
    0x2B: 0xFEF38BFC,
    0x7E: 0xFEF38B74,
}
HOST_QUEUE_TABLE = 0xFEF38994
HOST_QUEUE_FIRST_OPCODE = 0x07

# The header's low byte counts COMMANDS, not words.  The consumer's loop is:
#
#     f388c8: st   g4,0x40(fp)        cursor = queue + 2
#     f388cc: mov  0,r4
#     f388d0: ld   0x40(fp),g4
#     f388d4: ldos (g4),r7            one word: the command
#     f388d8: addo g4,2,g4 / st g4,0x40(fp)
#     ...     dispatch; a handler may consume further words from the cursor
#     f39078: lda  0xffff(r8),r8      r8 -= 1
#     f39084: bne  0xf388cc
#
# r8 starts as `header & 0xff` and is decremented once per dispatch, while
# the cursor advances by however many words the handler took.  For a one-word
# command the two readings coincide, which is why nothing has noticed; for
# 0x07 (two words) and 0x29 (one plus a digit per word) they do not.
#
# Writing the command count is correct under both readings - a handler has
# already consumed its arguments through the cursor by the time the loop
# decrements - so `host_command` and `send_commands` write it and `send`
# keeps its old word-count default for raw probing.
HOST_QUEUE_MAX_COMMANDS = 62

# Opcode 0x07 is the channel-option write command.  Its parameter byte is an
# option index and the next word is the value.  The dispatcher at 0xF38D50
# accepts indices through 0x4A.  Most land at channel + 0x14 + index*2;
# indices 2, 3 and 4 have dedicated handlers for +0x18/+0x1A/+0x1C, and
# 0x10, 0x32 and 0x3D have additional side effects.  The important protocol
# point is that this is configuration, not channel start.
HOST_SET_OPTION = 0x07
HOST_OPTION_MAX = 0x4A
# IOS uses this command to attach its AT-mode terminal to a channel.  The
# handler at 0xFEF38BFC calls 0xFEF48EC0 and deliberately does not start the
# modem state machine.  This matters: injecting datapump-side 0xA4 instead
# changes the reported call state to 5, where the ATD/ATA parser rejects call
# setup before it can notify IOS.
HOST_ENTER_AT_MODE = 0x2B

# Call setup and dialing, read out of the firmware's own handlers.
#
# The idle channel handler at 0xFEF345B0 tests for exactly six events:
# 0x20, 0x22, 0x25, 0x2A, 0x2E and 0xA4.  0x2A is the one IOS sends - its
# configure routine writes options 0x23, 0x24 and 0x01 and then issues 0x2A -
# so 0x2A, not 0xA4, is how a real host starts an idle channel.  0xA4 reaches
# the same handler, which is why injecting it appeared to work, but it is the
# datapump side's vocabulary and it also advances the reported call state.
HOST_ENTER_CALL_SETUP = 0x2A
# 0x29 is not accepted by the idle handler.  It belongs to the state after
# 0x2A, whose handler dispatches at 0xFEF34B70 and takes 0x21, 0x29, 0x2D,
# 0xB0, 0xB1 and 0xB2.
HOST_DIAL = 0x29

# IOS command 0x26 is a transparent path into the per-channel DSP command
# builder.  Its parameter byte is the number of body words, the next word is
# the DSP command (which may use both bytes), and that many words follow it.
HOST_DSP_COMMAND = 0x26

# The first datapump event accepted after 0x2A.  It is emitted by the DSP, not
# IOS.  `call_ready` remains useful for state-machine diagnostics, but a real
# answer start must use the downward command exposed by `start_answer` below.
DSP_CALL_READY = 0xA0
# The same value travels in the other direction to start the C53's answer
# state machine.  It is a DSP command, not the upward event above: the C53
# handler at 0x8707 creates the worker at 0x9DE5, which later reports A0 back
# to the i960 when its own supervision state reaches that phase.
DSP_ANSWER_START = 0xA0

# The three options IOS sets before it starts a call, from the driver's own
# configure routine in the IOS image.
HOST_OPTION_LINK_INITIATE = 0x01    # 0 answers, 1 originates
HOST_OPTION_SIGNALING = 0x23
HOST_OPTION_TONE_DETECT = 0x24

# What the dial handler at 0xFEF34E90 does with each digit word.  It reads one
# byte per 16-bit word through the cursor and translates it:
#
#     f34ee4: ldob (g5),g0
#     f34ee8: cmpib g0,0x7e / beq -> 16
#     f34efc: cmpib g0,0x2a / beq -> 14
#     f34f10: cmpib g0,0x23 / beq -> 15
#     f34f24: cmpib g0,0x2c / beq -> 96
#     f34f38: lda 0xd0(g0),g4 / cmpob g4,9 / ble  -> g0 - 0x30
#     f34f4c: lda 0x9f(g0),g4 / cmpob g4,25 / ble -> (g0 & 0xdf) - 0x37
#     f34f6c: otherwise                           -> g0 - 0x37
#
# Anything outside these ranges still produces a code, so the firmware does
# not reject it; this table is the set that means something, and `dial`
# checks against it rather than sending digits the DSP cannot use.
DIAL_DIGITS = "0123456789ABCDEFabcdef*#~,"


def channel_shared(channel: int) -> int:
    return SHARED_BASE + channel * CHANNEL_STRIDE


def channel_struct(channel: int) -> int:
    return CHANNEL_STRUCT_BASE + channel * CHANNEL_STRUCT_STRIDE


def host_tx(channel: int) -> int:
    """The module -> host queue, as the firmware computes it."""
    return HOST_TX_BASE + channel * HOST_QUEUE_STRIDE


def host_rx(channel: int) -> int:
    """The host -> module queue, as the firmware computes it."""
    return HOST_RX_BASE + channel * HOST_QUEUE_STRIDE


# -- what the header means, read out of the firmware -----------------------
#
# The two directions do not agree, which is why one reading of the header
# could never fit both.
#
# Host -> module, consumed at 0xF38898:
#
#     f3889c: ldos (g4),r8          the header
#     f388a0: lda  0xff,r4
#     f388b0: and  r8,r4,r8         count = header & 0xff
#     f388b4: addo 31,31,g13        62
#     f388b8: cmpos r8,g13 / bg     more than 62 words is the error path
#     f388c4: addo g4,2,g4          the body starts at queue+2
#
# so the low byte is the word count and the high byte is not looked at here.
#
# Module -> host, produced at 0xF31EEC:
#
#     f31ee0: ldob 0x341(r4),r6     a tag, from the channel structure
#     f31ee8: ldob 0x340(r4),r5     a word count
#     f31ef0: ldos (g1),g4 / cmpis g4,0 / bne    only when the host has cleared it
#     f31f04: shlo 1,r5,g2 / call 0xf2dc48       copy r5 words to queue+2
#     f31f10: shlo 8,r5,g4
#     f31f14: or   g4,r6,g4
#     f31f18: stos g4,(g5)          header = (count << 8) | tag
#
# so coming back the count is the HIGH byte and the low byte is a tag.
#
# These are decoders, not part of the transport: `collect` and `drain` copy
# mailboxes verbatim, and nothing calls these unless a caller asks for them.


def to_module_count(header: int) -> int:
    """Words in a header the module will consume; see 0xF388B0."""
    return header & 0xFF


def from_module_count(header: int) -> int:
    """Words in a header the module produced; see 0xF31F10."""
    return (header >> 8) & 0xFF


# The two replies the queue consumer itself produces, which is what a capture
# of the module -> host direction is mostly full of.  On a handler return of
# 1 it acknowledges with the bare opcode (0xF39058); on anything else it
# builds a two-word rejection (0xF3908C):
#
#     f3908c: ldos 0x2(r6),g0 / shlo 8,g0,g0 / or g0,0x7f,g0
#     f390a0: lda 0x340(r6),g2 / call 0xf31f90
#     f390a8: stos r7,(g0)      the rejected command word, verbatim
#
# so `007f 0729` is one message: a NAK, and the 0x29 command it refused.
HOST_NAK = 0x7F


def from_module_tag(header: int) -> int:
    """The tag byte the module put in a header; from 0x341 of the channel."""
    return header & 0xFF


def decode_from_module(message: "Message") -> tuple[int, list[int]]:
    """A module message as (tag, words), using the counts above.

    Raises if the count runs past what was captured, because a body that was
    not fully captured is not something to quietly truncate - widen the
    `drain` window instead.
    """
    count = from_module_count(message.header)
    if count > len(message.words):
        raise ValueError(f"header {message.header:#06x} claims {count} words "
                         f"but only {len(message.words)} were captured")
    return from_module_tag(message.header), message.words[:count]


@dataclass
class Message:
    """One mailbox, copied out whole.

    `words` is every word of the body as it sat in memory, not a prefix
    chosen by reading the header. Nothing here interprets the header: it is
    recorded beside the body so that whatever it turns out to mean can be
    worked out from captures rather than guessed at now.
    """

    channel: int
    words: list[int]
    header: int = 0

    def __str__(self) -> str:
        # Trailing zeros are dropped for legibility only; `words` keeps them.
        body = list(self.words)
        while body and body[-1] == 0:
            body.pop()
        return (f"channel {self.channel}: [{self.header:#06x}] "
                + " ".join(f"{word:04x}" for word in body))


@dataclass
class Host:
    """The host side of the six mailbox pairs.

    It is given the running machine so it can read and write the shared page
    the same way the real host would: through the bus, while the i960 runs.
    """

    cpu: object
    sent: list[Message] = field(default_factory=list)
    received: list[Message] = field(default_factory=list)
    issued: list[Message] = field(default_factory=list)
    drained: list[Message] = field(default_factory=list)

    # -- host -> module ----------------------------------------------------
    def can_post(self, channel: int) -> bool:
        """True when the header is clear.

        The consumer zeroing the header is the one piece of the protocol that
        is observed rather than assumed - both sides do it, on both halves of
        every page - so it is the only thing this class waits on.
        """
        return self.cpu.read(channel_shared(channel) + TO_MODULE, 2) == 0

    def post(self, channel: int, words: list[int], header: int | None = None,
             *, wait: bool = True) -> bool:
        """Write a body and then a header, as bits, with no interpretation.

        `header` defaults to the word count because that is what the module
        has been observed to accept in this direction, but it is a parameter:
        any value can be written, including one that does not describe the
        body, which is what probing the other direction's encoding needs.
        `wait=False` posts over an unconsumed message, which is a thing the
        real bus can do and which the collision work needed to reproduce.
        """
        if len(words) > MAILBOX_WORDS:
            raise ValueError(f"a mailbox body holds at most {MAILBOX_WORDS} "
                             f"words; got {len(words)}")
        if wait and not self.can_post(channel):
            return False
        mailbox = channel_shared(channel) + TO_MODULE
        for index, word in enumerate(words):
            self.cpu.write(mailbox + 2 + index * 2, word & 0xFFFF, 2)
        # The header goes last: it is what makes the message visible.
        value = len(words) if header is None else header
        self.cpu.write(mailbox, value & 0xFFFF, 2)
        self.sent.append(Message(channel, list(words), value & 0xFFFF))
        return True

    def command(self, channel: int, opcode: int, parameter: int = 0,
                extra: list[int] | None = None) -> bool:
        """Post one command: opcode in the low byte, parameter in the high."""
        words = [(parameter & 0xFF) << 8 | (opcode & 0xFF)]
        words.extend(extra or [])
        return self.post(channel, words)

    def start_channel(self, channel: int) -> bool:
        """Take one channel out of idle."""
        return self.command(channel, START_CHANNEL)

    def start_all(self) -> int:
        return sum(self.start_channel(channel) for channel in range(CHANNEL_COUNT))

    # -- module -> host ----------------------------------------------------
    def collect(self) -> list[Message]:
        """Take every mailbox that has a nonzero header, whole, and clear it.

        No word of this is interpreted. A nonzero header means there is a
        message - that much both sides demonstrate, by zeroing the header when
        they have taken one - and everything else is copied out as it sits:
        the header as found, and all MAILBOX_WORDS words of the body,
        regardless of what the header says about how many are meant.

        The earlier version read the header as a word count and skipped
        anything above 62. The module's replies carry 0x0101, so they all
        looked malformed, were never taken and were never acknowledged, and
        the module fell silent with a full outbox. A transport that decides
        which messages are real cannot be used to find out what the messages
        mean.
        """
        messages = []
        for channel in range(CHANNEL_COUNT):
            mailbox = channel_shared(channel) + TO_HOST
            header = self.cpu.read(mailbox, 2)
            if not header:
                continue
            words = [self.cpu.read(mailbox + 2 + i * 2, 2)
                     for i in range(MAILBOX_WORDS)]
            message = Message(channel, words, header)
            messages.append(message)
            self.received.append(message)
            self.cpu.write(mailbox, 0, 2)   # the acknowledgement
        return messages

    # -- the module's own host queues --------------------------------------
    def drain(self, window: int = HOST_QUEUE_WINDOW) -> list[Message]:
        """Take every host queue with a nonzero header and clear it.

        The same transport as `collect`, pointed at the other pair of queues -
        the ones at `+0x3C0` and `+0x3C4` of the channel structure, in the
        i960's own RAM rather than the page the datapump polls. Nothing is
        interpreted here either: a nonzero header means occupied, the header
        and `window` words after it are copied out as found, and the header is
        cleared.

        `window` is a capture width, not a message length - see
        HOST_QUEUE_WINDOW. Widen it to see more of the region; the words past
        the end of a message are whatever else is in that memory.
        """
        messages = []
        for channel in range(CHANNEL_COUNT):
            queue = host_tx(channel)
            header = self.cpu.read(queue, 2)
            if not header:
                continue
            words = [self.cpu.read(queue + 2 + i * 2, 2)
                     for i in range(window)]
            message = Message(channel, words, header)
            messages.append(message)
            self.drained.append(message)
            self.cpu.write(queue, 0, 2)
        return messages

    def send(self, channel: int, words: list[int], header: int | None = None,
             *, wait: bool = True) -> bool:
        """Write a body and then a header into the host -> module queue.

        `header` defaults to the number of words, which is what this class
        has always written and what single-word commands make correct either
        way.  `host_command` and `send_commands` pass an explicit header
        instead - see HOST_QUEUE_MAX_COMMANDS for why the two differ.
        """
        if len(words) * 2 + 2 > HOST_QUEUE_STRIDE:
            raise ValueError(f"a body of {len(words)} words does not fit "
                             f"within the {HOST_QUEUE_STRIDE:#x} channel "
                             f"spacing")
        queue = host_rx(channel)
        if wait and self.cpu.read(queue, 2):
            return False
        for index, word in enumerate(words):
            self.cpu.write(queue + 2 + index * 2, word & 0xFFFF, 2)
        value = len(words) if header is None else header
        self.cpu.write(queue, value & 0xFFFF, 2)
        self.issued.append(Message(channel, list(words), value & 0xFFFF))
        return True

    def host_command(self, channel: int, opcode: int, parameter: int = 0,
                     extra: list[int] | None = None) -> bool:
        """Send one command through the real IOS -> i960 queue.

        This is intentionally separate from `command`, which writes the
        i960/DSP shared page and uses the opposite (bit-7-set) vocabulary.
        """
        if not 0 <= opcode < 0x80:
            raise ValueError("an IOS -> i960 opcode must have bit 7 clear")
        words = [((parameter & 0xFF) << 8) | opcode]
        words.extend(extra or [])
        # One command, whatever its body costs; see HOST_QUEUE_MAX_COMMANDS.
        return self.send(channel, words, 1)

    def dsp_command(self, channel: int, command: int,
                    body: list[int]) -> bool:
        """Schedule a command on the DSP through IOS command ``0x26``.

        This uses the i960's real command builder and mailbox arbitration; it
        is deliberately different from :meth:`command`, which impersonates a
        message travelling in the opposite, DSP-to-i960 direction.
        """
        if not body:
            raise ValueError("a DSP command needs at least one body word")
        if len(body) > 0xFF:
            raise ValueError("a DSP command body holds at most 255 words")
        return self.host_command(channel, HOST_DSP_COMMAND, len(body),
                                 [command, *body])

    def datapump_event(self, channel: int, event: int,
                       parameter: int = 0) -> bool:
        """Deliver a datapump event to the i960-side channel state machine."""
        if not 0x80 <= event <= 0xFF:
            raise ValueError("a datapump event must have bit 7 set")
        return self.command(channel, event, parameter)

    def call_ready(self, channel: int) -> bool:
        """Report the DSP's first live-line event after call setup."""
        return self.datapump_event(channel, DSP_CALL_READY)

    def start_answer(self, channel: int) -> bool:
        """Apply answer-side bearer supervision through the real DSP path.

        IOS command 0x26 carries command 0xA0 down through the i960 builder.
        The placeholder body word is consumed by that builder; the C53 sees
        the one-word command and starts its own answer state machine.
        """
        return self.dsp_command(channel, DSP_ANSWER_START, [0])

    def set_option(self, channel: int, option: int, value: int) -> bool:
        """Set one channel option with host command 0x07."""
        if not 0 <= option <= HOST_OPTION_MAX:
            raise ValueError(f"option must be in 0..{HOST_OPTION_MAX:#x}")
        return self.host_command(channel, HOST_SET_OPTION, option, [value])

    def enter_at_mode(self, channel: int) -> bool:
        """Attach the firmware AT terminal without changing call state."""
        return self.host_command(channel, HOST_ENTER_AT_MODE)

    def enter_at_mode_all(self) -> int:
        return sum(self.enter_at_mode(channel) for channel in range(CHANNEL_COUNT))

    # -- call setup and dialing --------------------------------------------
    def send_commands(self, channel: int,
                      commands: list[tuple[int, int, list[int]]]) -> bool:
        """Send several commands in one message.

        Each entry is (opcode, parameter, extra words).  The header carries
        the number of commands, which is what the consumer's loop counts.
        """
        if len(commands) > HOST_QUEUE_MAX_COMMANDS:
            raise ValueError(f"the consumer rejects more than "
                             f"{HOST_QUEUE_MAX_COMMANDS} commands in one "
                             f"message; got {len(commands)}")
        words: list[int] = []
        for opcode, parameter, extra in commands:
            if not 0 <= opcode < 0x80:
                raise ValueError("an IOS -> i960 opcode must have bit 7 clear")
            words.append(((parameter & 0xFF) << 8) | opcode)
            words.extend(word & 0xFFFF for word in extra)
        return self.send(channel, words, len(commands))

    def enter_call_setup(self, channel: int) -> bool:
        """Start an idle channel the way IOS does, with 0x2A."""
        return self.host_command(channel, HOST_ENTER_CALL_SETUP)

    def dial(self, channel: int, digits: str) -> bool:
        """Send a dial string with host command 0x29.

        The wire format is the command word `(ndigits << 8) | 0x29` followed
        by one 16-bit word per digit, each holding the character's ASCII code
        in its low byte.  The handler at 0xFEF34E90 reads exactly `ndigits`
        words through the cursor, translates each one and builds DSP message
        0x8A of length `ndigits + 2` on the queue at `channel + 0x2B4`.

        This is a single command and it must be its own message, sent after
        `configure_call` and after the channel has had time to move on.  The
        idle handler does not accept 0x29 at all, and the handler 0x2A
        installs NAKs it if it arrives immediately.
        """
        return self.send_commands(channel, [self._dial_command(digits)])

    def configure_call(self, channel: int, *, signaling: int = 0,
                       tone_detect: int = 0, originate: bool = True) -> bool:
        """Configure the channel and take it out of idle.

        The IOS driver's own order: options 0x23, 0x24 and 0x01, then 0x2A.
        IOS posts these as four separate messages; they are sent as one here
        because the consumer's loop handles several commands per message and
        the module acknowledges all four either way.

        The dial does NOT belong in this message.  Appending 0x29 to it gets
        the digits rejected: the module acknowledges 0x07, 0x07, 0x07 and
        0x2A and then answers the dial with a 0x7F NAK carrying the command
        word back.  0x2A installs the handler that can accept 0x29, but the
        channel is not ready for digits in the same breath - see `dial`.
        """
        return self.send_commands(channel, [
            (HOST_SET_OPTION, HOST_OPTION_SIGNALING, [signaling]),
            (HOST_SET_OPTION, HOST_OPTION_TONE_DETECT, [tone_detect]),
            (HOST_SET_OPTION, HOST_OPTION_LINK_INITIATE, [1 if originate else 0]),
            (HOST_ENTER_CALL_SETUP, 0, []),
        ])

    @staticmethod
    def _dial_command(digits: str) -> tuple[int, int, list[int]]:
        if not digits:
            raise ValueError("a dial string needs at least one digit")
        if len(digits) > 0xFF:
            raise ValueError("the digit count is a byte of the command word")
        bad = sorted(set(digits) - set(DIAL_DIGITS))
        if bad:
            raise ValueError(f"the dial handler has no translation for "
                             f"{''.join(bad)!r}; it accepts {DIAL_DIGITS}")
        return (HOST_DIAL, len(digits), [ord(digit) for digit in digits])

    # -- inspection --------------------------------------------------------
    def dsp_queue(self, channel: int) -> dict[str, object]:
        """The builder's accumulator and the page it posts through.

        This is a read of memory and nothing else: the accumulator byte, the
        page pointer the builder uses, and that page's header and body copied
        verbatim the way `collect` copies one.  Nothing here decides whether
        a message is present or what it means.
        """
        block = channel_struct(channel)
        page = self.cpu.read(block + DSP_BUILDER_PAGE)
        header, words = 0, []
        if page:
            header = self.cpu.read(page, 2)
            words = [self.cpu.read(page + 2 + index * 2, 2)
                     for index in range(MAILBOX_WORDS)]
        return {
            "fill": self.cpu.read(block + DSP_BUILDER_FILL, 1),
            "page": page,
            "header": header,
            "words": words,
        }

    def channel_state(self, channel: int) -> dict[str, int]:
        """The channel fields the command handlers touch."""
        block = channel_struct(channel)
        return {
            "state_28c": self.cpu.read(block + 0x28C, 2),
            "flags_82": self.cpu.read(block + 0x82, 2),
            "f8": self.cpu.read(block + 0xF8, 2),
            "options_f4": self.cpu.read(block + 0xF4, 2),
            "handler": self.cpu.read(block + 0x10),
            "to_host": self.cpu.read(block + 0x334),
            "to_module": self.cpu.read(block + 0x338),
            "dp_tx": self.cpu.read(block + 0x3C0),
            "dp_rx": self.cpu.read(block + 0x3C4),
        }
