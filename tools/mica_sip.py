#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""MICA as a SIP extension: register with Asterisk on a number and answer.

This is the gateway .build/mica_line was left a place for. It registers with
a SIP server (Asterisk, or anything that takes a REGISTER with digest auth)
as one number, answers each INVITE on it with PCMU at 20 ms, and joins the
RTP stream to a board: mica_line --seconds 0, which boots, answers on
channel 0 and exchanges 160-octet PCMU blocks on its stdin and stdout until
this side closes them. One RTP packet is one block.

What matters for a modem is the clock. The caller's ATA owns the 8 kHz
clock of the call, and ours runs a few tens of ppm away from it, so the
gateway never plays out on its own clock: each 20 ms tick hands MICA one
block from a jitter buffer and sends one of MICA's blocks back, and the tick
period is trimmed - at most 300 ppm - to hold the buffer's floor at its
target depth.
MICA's audio therefore leaves at the caller's rate, the way a real MICA on a
T1 follows the line's clock, and the buffer never slips a sample however
long the call. Nothing is transcoded, and only PCMU is offered: no A-law
(the Portware is not set up for it yet), no telephone-event, no comfort
noise.

The board is booted before the call rings: a spare mica_line is started at
registration and after each call, and waits, booted, at its first block, so
an INVITE is answered at once. The board runs only as fast as blocks are
exchanged, so waiting costs it nothing.

    python3 tools/mica_sip.py --server pbx.lan --user 5000 --password secret

The modem's serial side - the call's data, once it is up - is --dte-pty, a
pseudo-terminal at a fixed path, or --dte-tcp, a TCP port for one client at
a time. Either lasts for the life of the gateway, like a modem's serial port,
and each call's board is handed it (mica_line --dte-fd). With
--dte-result-codes the DTE also sees RING, CONNECT and NO CARRIER.

    python3 tools/mica_sip.py --server pbx.lan --user 5000 --dte-pty /tmp/ttyMICA
    python3 tools/mica_sip.py --server pbx.lan --user 5000 --dte-tcp 7000

The password can come from MICA_SIP_PASSWORD instead. See README.md for the
Asterisk side, and tools/mica_sip_loopback.py for a test call that needs no
Asterisk.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import queue
import random
import re
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import tty

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BLOCK = 160
IDLE = b"\xff" * BLOCK
PT_PCMU = 0
USER_AGENT = "MicaEmu"
ALLOW = "INVITE, ACK, CANCEL, BYE, OPTIONS, NOTIFY, INFO, UPDATE"

T1, T2 = 0.5, 4.0
SPIN = 0.003    # the last part of each 20 ms tick, busy-waited


def log(message: str) -> None:
    sys.stderr.write(time.strftime("%H:%M:%S ") + message + "\n")
    sys.stderr.flush()


def token(bits: int = 48) -> str:
    return "%0*x" % (bits // 4, random.getrandbits(bits))


# --- SIP messages ---------------------------------------------------------

COMPACT = {"v": "via", "f": "from", "t": "to", "i": "call-id", "m": "contact",
           "l": "content-length", "c": "content-type", "k": "supported"}


class Message:
    """One SIP request or response. Headers keep their order and spelling,
    because a response copies the request's Via, From, To and CSeq back."""

    def __init__(self, first: str, headers: list, body: bytes):
        self.first = first
        self.headers = headers
        self.body = body
        parts = first.split(" ", 2)
        if parts[0] == "SIP/2.0":
            self.method, self.uri = None, None
            self.code = int(parts[1])
        else:
            self.method, self.uri = parts[0], parts[1]
            self.code = None

    @staticmethod
    def parse(data: bytes):
        head, _, body = data.partition(b"\r\n\r\n")
        lines = head.decode("utf-8", "replace").split("\r\n")
        headers = []
        for line in lines[1:]:
            if line[:1] in (" ", "\t") and headers:
                headers[-1] = (headers[-1][0], headers[-1][1] + " " + line.strip())
            elif ":" in line:
                name, value = line.split(":", 1)
                headers.append((name.strip(), value.strip()))
        message = Message(lines[0], headers, body)
        length = message.get("content-length")
        if length is not None and length.isdigit():
            message.body = body[:int(length)]
        return message

    def get_all(self, name: str) -> list:
        name = name.lower()
        return [v for n, v in self.headers if COMPACT.get(n.lower(), n.lower()) == name]

    def get(self, name: str):
        values = self.get_all(name)
        return values[0] if values else None

    def cseq(self):
        number, method = self.get("cseq").split()
        return int(number), method.upper()

    def branch(self):
        match = re.search(r";\s*branch=([^;,\s]+)", self.get("via") or "")
        return match.group(1) if match else None


def build(first: str, headers: list, body: bytes = b"") -> bytes:
    lines = [first] + ["%s: %s" % h for h in headers]
    lines.append("Content-Length: %d" % len(body))
    return ("\r\n".join(lines) + "\r\n\r\n").encode() + body


def tag_of(header: str):
    match = re.search(r";\s*tag=([^;>\s]+)", header or "")
    return match.group(1) if match else None


def uri_of(header: str) -> str:
    match = re.search(r"<([^>]*)>", header)
    return match.group(1) if match else header.split(";")[0].strip()


def digest(challenge: str, method: str, uri: str, user: str, password: str) -> str:
    """The Authorization value answering a Digest challenge (RFC 2617, and
    RFC 7616's SHA-256 where the server asks for it)."""
    params = {k.lower(): (q if q else v) for k, _, q, v in
              re.findall(r'(\w+)\s*=\s*("([^"]*)"|([^\s,]+))', challenge)}
    algorithm = params.get("algorithm", "MD5")
    base = algorithm.upper().replace("-SESS", "")
    hash_ = {"MD5": hashlib.md5, "SHA-256": hashlib.sha256}[base]
    h = lambda s: hash_(s.encode()).hexdigest()
    realm, nonce = params.get("realm", ""), params.get("nonce", "")
    cnonce = token(64)
    ha1 = h("%s:%s:%s" % (user, realm, password))
    if algorithm.upper().endswith("-SESS"):
        ha1 = h("%s:%s:%s" % (ha1, nonce, cnonce))
    ha2 = h("%s:%s" % (method, uri))
    fields = ['username="%s"' % user, 'realm="%s"' % realm, 'nonce="%s"' % nonce,
              'uri="%s"' % uri, "algorithm=%s" % algorithm]
    qops = [q.strip() for q in params.get("qop", "").split(",")]
    if "auth" in qops:
        nc = "00000001"
        response = h("%s:%s:%s:%s:auth:%s" % (ha1, nonce, nc, cnonce, ha2))
        fields += ["qop=auth", "nc=%s" % nc, 'cnonce="%s"' % cnonce]
    else:
        response = h("%s:%s:%s" % (ha1, nonce, ha2))
    fields.insert(4, 'response="%s"' % response)
    if "opaque" in params:
        fields.append('opaque="%s"' % params["opaque"])
    return "Digest " + ", ".join(fields)


def supported_challenge(values: list):
    for value in values:
        match = re.search(r"algorithm\s*=\s*\"?([\w-]+)", value)
        algorithm = (match.group(1) if match else "MD5").upper().replace("-SESS", "")
        if value.lower().startswith("digest") and algorithm in ("MD5", "SHA-256"):
            return value
    return None


def sdp_offer(ip: str, port: int, version: int, session: int) -> bytes:
    return ("v=0\r\n"
            "o=mica %d %d IN IP4 %s\r\n"
            "s=MicaEmu\r\n"
            "c=IN IP4 %s\r\n"
            "t=0 0\r\n"
            "m=audio %d RTP/AVP 0\r\n"
            "a=rtpmap:0 PCMU/8000\r\n"
            "a=ptime:20\r\n"
            "a=sendrecv\r\n" % (session, version, ip, ip, port)).encode()


def sdp_audio(body: bytes):
    """(address, port, formats) of an SDP's audio stream, or None."""
    address, media = None, None
    for line in body.decode("utf-8", "replace").splitlines():
        if line.startswith("c=") and len(line.split()) >= 3:
            address = line.split()[2].split("/")[0]
            if media:
                media[0] = address
        elif line.startswith("m=audio") and media is None:
            fields = line.split()
            media = [address, int(fields[1]), fields[3:]]
    return tuple(media) if media else None


# --- RTP and the far end's clock -----------------------------------------

class JitterBuffer:
    """The far end's audio by RTP timestamp, played out 160 samples at a
    time. Packets may be any length. Play-out starts once `target` samples
    are held.

    When the buffer runs dry - nothing at or after the play point has come -
    it plays one block of idle and holds its place, so the packet that was
    due plays when it arrives instead of being dropped as late: the buffer
    stretches by 20 ms. A path that delivers in bursts so costs one idle
    block per 20 ms of the worst burst, once, rather than a block for every
    packet of every burst; and the bursts come mostly while MICA sends its
    answer tone, when the caller's audio is silence anyway. A sample missing
    with later ones already here (a lost packet) plays as 0xFF."""

    def __init__(self, target: int):
        self.target = target
        self.lock = threading.Lock()
        self.reset()
        self.late = self.missing = self.resyncs = self.stretches = 0

    def reset(self) -> None:
        self.buffer, self.have = bytearray(), bytearray()
        self.base = None       # the timestamp of buffer[0]
        self.playing = False

    def push(self, timestamp: int, payload: bytes) -> None:
        with self.lock:
            if self.base is None:
                self.base = timestamp
            offset = (timestamp - self.base) & 0xFFFFFFFF
            if offset >= 1 << 31:
                offset -= 1 << 32
            if not -16000 < offset < 16000:
                # A jump of two seconds is a new stream, not jitter.
                self.resyncs += 1
                self.reset()
                self.base, offset = timestamp, 0
            if offset < 0:
                self.late += 1
                payload, offset = payload[-offset:], 0
            end = offset + len(payload)
            if end > len(self.buffer):
                grow = end - len(self.buffer)
                self.buffer += b"\xff" * grow
                self.have += b"\x00" * grow
            self.buffer[offset:end] = payload
            self.have[offset:end] = b"\x01" * len(payload)

    def pop(self):
        """(block, depth before it) - the block None while filling."""
        with self.lock:
            depth = len(self.buffer)
            if not self.playing:
                if self.base is None or depth < self.target:
                    return None, depth
                self.playing = True
            if depth == 0:
                self.stretches += 1
                return IDLE, 0
            block = bytes(self.buffer[:BLOCK]).ljust(BLOCK, b"\xff")
            self.missing += BLOCK - self.have[:BLOCK].count(1)
            del self.buffer[:BLOCK], self.have[:BLOCK]
            self.base = (self.base + BLOCK) & 0xFFFFFFFF
            return block, depth


class Follower:
    """The tick period that follows the far end's clock, from the jitter
    buffer's depth before each tick's block is taken.

    It steers on the buffer's floor - its least depth over a two-second
    window - not its average, since on a bursty path the average is mostly
    the bursts. The floor is held at `target`: 100 ppm faster per block of
    floor above it, slower below, and never more than 300 ppm either way,
    which covers any two real clocks (a VG224 measured 40 ppm off this Mac).
    Between windows the period is steady, so MICA's audio leaves evenly."""

    WINDOW = 100
    GAIN = 100e-6 / BLOCK
    LIMIT = 300e-6

    def __init__(self, target: int):
        self.target = target
        self.floor = None
        self.window_floor = None
        self.ticks = 0
        self.trim = 0.0

    def period(self, depth=None) -> float:
        """The period after a tick that saw `depth` (None: not playing)."""
        if depth is not None:
            self.window_floor = depth if self.window_floor is None else min(self.window_floor, depth)
            self.ticks += 1
            if self.ticks >= self.WINDOW:
                self.floor, self.window_floor, self.ticks = self.window_floor, None, 0
                error = self.floor - self.target
                self.trim = max(-self.LIMIT, min(self.LIMIT, self.GAIN * error))
        return 0.02 * (1.0 - self.trim)


class Dte:
    """The modem's serial side, kept for the life of the gateway: a
    pseudo-terminal at `pty_link`, or a TCP listener on `tcp` ([HOST:]PORT)
    relayed to a socket pair. `fd` is what each call's board is handed.

    Over TCP one client is served at a time; with none connected, what the
    call receives is read off the pair and dropped, so the board never
    waits on it."""

    def __init__(self, pty_link=None, tcp=None):
        self.pty_link = pty_link
        self.client = None
        self.lock = threading.Lock()
        if pty_link:
            self.master, self.slave = os.openpty()
            tty.setraw(self.slave)
            self.device = os.ttyname(self.slave)
            temporary = pty_link + ".new"
            if os.path.lexists(temporary):
                os.unlink(temporary)
            os.symlink(self.device, temporary)
            os.replace(temporary, pty_link)
            self.fd = self.master
            self.description = "%s -> %s" % (pty_link, self.device)
        else:
            host, _, port = tcp.rpartition(":")
            self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.listener.bind((host or "127.0.0.1", int(port)))
            self.listener.listen(1)
            self.ours, self.theirs = socket.socketpair()
            self.fd = self.theirs.fileno()
            self.description = "tcp %s:%s" % (host or "127.0.0.1", port)
            threading.Thread(target=self._relay, daemon=True).start()

    def _relay(self) -> None:
        while True:
            watch = [self.listener, self.ours] + ([self.client] if self.client else [])
            readable, _, _ = select.select(watch, [], [])
            if self.listener in readable:
                client, address = self.listener.accept()
                if self.client:
                    client.close()      # one at a time
                else:
                    client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    with self.lock:
                        self.client = client
                    log("dte: client %s:%d connected" % address[:2])
            if self.ours in readable:
                data = self.ours.recv(65536)
                if self.client:
                    try:
                        self.client.sendall(data)
                    except OSError:
                        self._drop_client()
            if self.client and self.client in readable:
                try:
                    data = self.client.recv(65536)
                except OSError:
                    data = b""
                if data:
                    self.ours.sendall(data)
                else:
                    self._drop_client()

    def _drop_client(self) -> None:
        with self.lock:
            if self.client:
                self.client.close()
                self.client = None
        log("dte: client disconnected")

    def ring(self) -> None:
        """RING, as a modem in auto-answer reports an incoming call."""
        text = b"\r\nRING\r\n"
        try:
            if self.pty_link:
                os.write(self.master, text)
            else:
                with self.lock:
                    if self.client:
                        self.client.sendall(text)
        except OSError:
            pass

    def close(self) -> None:
        if self.pty_link and os.path.islink(self.pty_link) and os.readlink(self.pty_link) == self.device:
            os.unlink(self.pty_link)


class Child:
    """A process exchanging 160-octet blocks on its stdin and stdout, with
    its blocks collected as they come. `ready` is set at its first block.
    `pass_fds` are descriptors it inherits (the DTE)."""

    def __init__(self, argv: list, env=None, pass_fds=()):
        self.argv = argv
        self.process = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        bufsize=0, env=env, pass_fds=pass_fds)
        self.blocks = queue.Queue()
        self.ready = threading.Event()
        self.ended = threading.Event()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        out = self.process.stdout
        while True:
            block = b""
            while len(block) < BLOCK:
                chunk = out.read(BLOCK - len(block))
                if not chunk:
                    break
                block += chunk
            if len(block) < BLOCK:
                break
            self.ready.set()
            self.blocks.put(block)
        self.ended.set()
        self.ready.set()

    def write(self, block: bytes) -> bool:
        try:
            self.process.stdin.write(block)
            return True
        except (BrokenPipeError, OSError, ValueError):
            return False

    def close(self, timeout: float = 10.0):
        """Close its stdin - the hangup - and return its exit status."""
        try:
            self.process.stdin.close()
        except OSError:
            pass
        try:
            return self.process.wait(timeout)
        except subprocess.TimeoutExpired:
            self.process.kill()
            return self.process.wait()


class Media:
    """One call's audio: a Child joined to an RTP stream.

    Each tick sends the child's next block and hands it the next block from
    the jitter buffer. With `follow` the tick period is trimmed to hold the
    buffer at its target, so the child's audio leaves at the far end's rate;
    without it the period is 20 ms scaled by `ppm`, the master clock of a
    test caller.

    `lead` blocks of idle are handed over before the first tick, so the
    child runs that far ahead of the clock: a block that takes it longer
    than 20 ms uses up the lead rather than leaving a gap in its audio."""

    def __init__(self, child: Child, sock: socket.socket, remote, target_ms: float,
                 follow: bool = True, ppm: float = 0.0, lead: int = 0, name: str = "media",
                 trace=None):
        self.child = child
        self.sock = sock
        self.remote = remote
        self.latched = False
        self.jitter = JitterBuffer(int(target_ms * 8))
        self.follow = follow
        self.lead = lead
        # With a trace file: "r <time> <seq> <timestamp> <octets>" per packet
        # received, "t <time> <depth> <reply>" per tick, time from start.
        self.trace = trace
        self.period = 0.02 * (1.0 + ppm * 1e-6)
        self.name = name
        self.stopped = threading.Event()
        self.ended = threading.Event()
        self.seq, self.timestamp, self.ssrc = random.getrandbits(16), random.getrandbits(32), random.getrandbits(32)
        self.remote_ssrc = None
        self.received = self.foreign = self.sent = self.child_late = 0
        self.last_received = None
        self.depth_ms = 0.0
        self.trim_ppm = 0.0
        self.clock_slips = 0
        self.started = None

    def start(self) -> None:
        self.started = time.monotonic()
        for _ in range(self.lead):
            self.child.write(IDLE)
        threading.Thread(target=self._receive, daemon=True).start()
        threading.Thread(target=self._clock, daemon=True).start()

    def _receive(self) -> None:
        self.sock.settimeout(0.2)
        while not self.stopped.is_set():
            try:
                data, source = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(data) < 12 or data[0] >> 6 != 2:
                continue
            count, extension, padding = data[0] & 0x0F, data[0] & 0x10, data[0] & 0x20
            pt = data[1] & 0x7F
            _, timestamp, ssrc = struct.unpack("!HII", data[2:12])
            offset = 12 + 4 * count
            if extension and len(data) >= offset + 4:
                offset += 4 + 4 * struct.unpack("!H", data[offset + 2:offset + 4])[0]
            end = len(data) - (data[-1] if padding else 0)
            if pt != PT_PCMU or offset >= end:
                self.foreign += 1
                continue
            if not self.latched:
                # Symmetric RTP: answer where the audio comes from.
                self.latched = True
                if source != self.remote:
                    log("%s: RTP comes from %s:%d, sending there" % (self.name, *source))
                    self.remote = source
            if ssrc != self.remote_ssrc:
                if self.remote_ssrc is not None:
                    log("%s: the far end's SSRC changed; restarting the buffer" % self.name)
                    with self.jitter.lock:
                        self.jitter.reset()
                self.remote_ssrc = ssrc
            if self.trace:
                self.trace.write("r %.6f %d %d %d\n" % (time.monotonic() - self.started,
                                                        struct.unpack("!H", data[2:4])[0], timestamp, end - offset))
            self.jitter.push(timestamp, data[offset:end])
            self.received += 1
            self.last_received = time.monotonic()

    def _send(self, block: bytes) -> None:
        header = struct.pack("!BBHII", 0x80, PT_PCMU | (0x80 if self.sent == 0 else 0),
                             self.seq, self.timestamp, self.ssrc)
        try:
            self.sock.sendto(header + block, self.remote)
        except OSError:
            pass
        self.seq = (self.seq + 1) & 0xFFFF
        self.timestamp = (self.timestamp + BLOCK) & 0xFFFFFFFF
        self.sent += 1

    def _clock(self) -> None:
        follower = Follower(self.jitter.target)
        period = self.period
        due = time.monotonic()
        while not self.stopped.is_set():
            due += period
            wait = due - time.monotonic()
            if wait > SPIN:
                # sleep() wakes up to 5 ms late on macOS, and a V.90
                # downstream wants its packets as evenly spaced as a T1's
                # frames: sleep most of the way, then spin to the tick.
                time.sleep(wait - SPIN)
            while time.monotonic() < due:
                pass
            if wait < -0.1:
                self.clock_slips += 1
                due = time.monotonic()

            try:
                block = self.child.blocks.get_nowait()
            except queue.Empty:
                block = IDLE
                if self.child.ready.is_set():
                    self.child_late += 1
            if block is None or self.child.ended.is_set() and block is IDLE:
                break
            self._send(block)

            reply, depth = self.jitter.pop()
            if self.trace:
                self.trace.write("t %.6f %d %d\n" % (time.monotonic() - self.started, depth, reply is not None))
            if self.follow:
                period = follower.period(depth if reply is not None else None)
                self.trim_ppm = follower.trim * 1e6
                if follower.floor is not None:
                    self.depth_ms = follower.floor / 8.0
            if not self.child.write(IDLE if reply is None else reply):
                break
        self.ended.set()

    def stop(self) -> None:
        self.stopped.set()

    def report(self) -> str:
        j = self.jitter
        return ("%.0f s: RTP in %d, out %d, other payloads %d; buffer floor %.1f ms, clock trim %+.0f ppm; "
                "stretches %d, missing samples %d, late packets %d, resyncs %d; child late %d, clock slips %d" %
                (time.monotonic() - (self.started or time.monotonic()), self.received, self.sent,
                 self.foreign, self.depth_ms, self.trim_ppm, j.stretches, j.missing, j.late, j.resyncs,
                 self.child_late, self.clock_slips))


# --- the user agent -------------------------------------------------------

class Call:
    def __init__(self, invite: Message, source, to_tag: str):
        self.invite = invite
        self.source = source
        self.call_id = invite.get("call-id")
        self.to_tag = to_tag
        self.remote_from = invite.get("from")
        self.local_to = invite.get("to") + ";tag=" + to_tag
        self.remote_target = uri_of(invite.get("contact") or invite.get("from"))
        self.route = invite.get_all("record-route")
        self.cseq = random.randint(1, 10000)
        self.media = None
        self.rtp = None
        self.answered = False
        self.acked = False
        self.last_response = None
        self.retransmit_at = None
        self.retransmit_interval = T1
        self.retransmit_until = None
        self.sdp_version = 1
        self.session = random.getrandbits(30)
        self.last_report = time.monotonic()
        self.started = time.monotonic()


class Agent:
    def __init__(self, args):
        self.args = args
        host, _, port = args.server.partition(":")
        self.server = (socket.gethostbyname(host), int(port or 5060))
        self.domain = args.domain or host
        self.user = args.user
        self.auth_user = args.auth_user or args.user
        self.password = args.password
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.connect(self.server)
        self.ip = args.local_ip or probe.getsockname()[0]
        probe.close()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", args.sip_port))
        self.port = self.sock.getsockname()[1]
        self.contact = "<sip:%s@%s:%d>" % (self.user, self.ip, self.port)

        self.transactions = {}    # branch -> [data, next, interval, give_up, handler]
        self.register_call_id = token(64) + "@" + self.ip
        self.register_tag = token()
        self.register_cseq = 0
        self.register_at = 0.0
        self.registered_until = 0.0

        self.call = None
        self.spare = None
        self.calls = 0
        self.quitting = False
        self.dte = Dte(args.dte_pty, args.dte_tcp) if args.dte_pty or args.dte_tcp else None
        if self.dte:
            log("dte: " + self.dte.description)

    # sending

    def send(self, data: bytes, address=None) -> None:
        self.sock.sendto(data, address or self.server)

    def via(self, branch: str) -> str:
        return "SIP/2.0/UDP %s:%d;rport;branch=%s" % (self.ip, self.port, branch)

    def request(self, method: str, uri: str, headers: list, handler, body: bytes = b"") -> None:
        branch = "z9hG4bK" + token(64)
        data = build("%s %s SIP/2.0" % (method, uri),
                     [("Via", self.via(branch)), ("Max-Forwards", "70")] + headers +
                     [("User-Agent", USER_AGENT)], body)
        now = time.monotonic()
        self.transactions[branch] = [data, now + T1, T1, now + 32.0, handler]
        self.send(data)

    def respond(self, request: Message, source, code: int, reason: str,
                headers: list = (), body: bytes = b"", to_tag=None) -> bytes:
        vias = request.get_all("via")
        top = vias[0]
        if re.search(r";\s*rport(?=;|$)", top):
            top = re.sub(r";\s*rport(?=;|$)", ";rport=%d;received=%s" % (source[1], source[0]), top)
        to = request.get("to")
        if to_tag and not tag_of(to):
            to += ";tag=" + to_tag
        lines = [("Via", top)] + [("Via", v) for v in vias[1:]]
        lines += [("From", request.get("from")), ("To", to),
                  ("Call-ID", request.get("call-id")), ("CSeq", request.get("cseq"))]
        lines += list(headers) + [("User-Agent", USER_AGENT)]
        data = build("SIP/2.0 %d %s" % (code, reason), lines, body)
        self.send(data, source)
        return data

    # registration

    def register(self, authorization=None, expires=None) -> None:
        expires = self.args.expires if expires is None else expires
        self.register_cseq += 1
        uri = "sip:" + self.domain
        headers = [("From", "<sip:%s@%s>;tag=%s" % (self.user, self.domain, self.register_tag)),
                   ("To", "<sip:%s@%s>" % (self.user, self.domain)),
                   ("Call-ID", self.register_call_id),
                   ("CSeq", "%d REGISTER" % self.register_cseq),
                   ("Contact", self.contact), ("Expires", str(expires)), ("Allow", ALLOW)]
        if authorization:
            headers.append(authorization)
        self.register_at = float("inf")
        self.request("REGISTER", uri, headers,
                     lambda response: self.registered(response, uri, bool(authorization), expires))

    def registered(self, response, uri: str, authorized: bool, expires: int) -> None:
        now = time.monotonic()
        # An unregister is answered if challenged, and otherwise left be.
        if expires == 0 and (response is None or response.code not in (401, 407)):
            return
        if response is None:
            log("register: no answer from %s:%d; retrying in 30 s" % self.server)
            self.register_at = now + 30
        elif response.code in (401, 407):
            header = "www-authenticate" if response.code == 401 else "proxy-authenticate"
            challenge = supported_challenge(response.get_all(header))
            stale = challenge and re.search(r"stale\s*=\s*\"?true", challenge, re.I)
            if challenge is None:
                log("register: no challenge this agent can answer: %s" % response.get_all(header))
                self.register_at = now + 60
            elif authorized and not stale:
                log("register: %s rejected the password for %s" % (self.domain, self.auth_user))
                self.register_at = now + 60
            else:
                name = "Authorization" if response.code == 401 else "Proxy-Authorization"
                self.register((name, digest(challenge, "REGISTER", uri, self.auth_user, self.password)), expires)
        elif 200 <= response.code < 300:
            granted = expires
            for contact in response.get_all("contact"):
                match = re.search(r";\s*expires=(\d+)", contact)
                if match and ("@%s:%d" % (self.ip, self.port)) in contact:
                    granted = int(match.group(1))
            if response.get("expires") and response.get("expires").isdigit() and not any(
                    "expires=" in c for c in response.get_all("contact")):
                granted = int(response.get("expires"))
            if self.registered_until < now:
                log("registered as %s@%s for %d s; contact %s" % (self.user, self.domain, granted, self.contact))
            self.registered_until = now + granted
            self.register_at = now + max(10, granted * 0.8)
        else:
            log("register: %d %s; retrying in 60 s" % (response.code, response.first.split(" ", 2)[-1]))
            self.register_at = now + 60

    # the board

    def board_argv(self) -> list:
        argv = [self.args.mica_line, "--map", self.args.map, "--seconds", "0",
                "--prime", str(self.args.prime_blocks)]
        if self.args.capture_dir:
            stem = os.path.join(self.args.capture_dir, time.strftime("call-%Y%m%d-%H%M%S"))
            argv += ["--capture", stem + "-mica.pcmu", "--capture-peer", stem + "-caller.g711"]
        if self.dte:
            argv += ["--dte-fd", str(self.dte.fd)]
            if self.args.dte_result_codes:
                argv.append("--dte-result-codes")
        return argv

    def ensure_spare(self) -> None:
        if self.spare is None and not self.quitting:
            self.spare = Child(self.board_argv(), pass_fds=(self.dte.fd,) if self.dte else ())

    # incoming

    def handle(self, message: Message, source) -> None:
        if message.code is not None:
            branch = message.branch()
            transaction = self.transactions.get(branch)
            if transaction and message.code >= 200:
                del self.transactions[branch]
                transaction[4](message)
            elif transaction:
                transaction[1] = time.monotonic() + T2
            return

        method = message.method
        call = self.call
        in_call = call is not None and message.get("call-id") == call.call_id
        if method == "INVITE" and not tag_of(message.get("to")):
            if in_call:
                if call.last_response:          # a retransmission
                    self.send(call.last_response, source)
                return
            self.invite(message, source)
        elif method == "INVITE":
            if not in_call or tag_of(message.get("to")) != call.to_tag:
                self.respond(message, source, 481, "Call/Transaction Does Not Exist")
                return
            audio = sdp_audio(message.body) if message.body else None
            if audio and call.media:
                call.media.remote = (audio[0], audio[1])
                call.media.latched = False
                log("call: re-INVITE moves RTP to %s:%d" % call.media.remote)
            call.sdp_version += 1
            call.last_response = self.respond(message, source, 200, "OK", self.answer_headers(), self.answer_sdp(call),
                                              call.to_tag)
        elif method == "ACK":
            if in_call:
                call.acked = True
                call.retransmit_at = None
        elif method == "CANCEL":
            self.respond(message, source, 200, "OK")
            if in_call and not call.answered:
                self.respond(call.invite, call.source, 487, "Request Terminated", to_tag=call.to_tag)
                log("call: cancelled by the caller")
                self.end_call(send_bye=False)
        elif method == "BYE":
            if in_call:
                self.respond(message, source, 200, "OK")
                log("call: the far end hung up")
                self.end_call(send_bye=False)
            else:
                self.respond(message, source, 481, "Call/Transaction Does Not Exist")
        elif method in ("OPTIONS", "NOTIFY", "INFO", "UPDATE"):
            headers = [("Allow", ALLOW), ("Accept", "application/sdp")] if method == "OPTIONS" else []
            self.respond(message, source, 200, "OK", headers)
        else:
            self.respond(message, source, 501, "Not Implemented")

    def answer_headers(self) -> list:
        return [("Contact", self.contact), ("Allow", ALLOW), ("Content-Type", "application/sdp")]

    def answer_sdp(self, call: Call) -> bytes:
        return sdp_offer(self.ip, call.rtp.getsockname()[1], call.sdp_version, call.session)

    def invite(self, message: Message, source) -> None:
        caller = message.get("from")
        if self.call is not None:
            log("call: busy; refusing %s" % caller)
            self.respond(message, source, 486, "Busy Here", to_tag=token())
            return
        audio = sdp_audio(message.body) if message.body else None
        if audio is None or str(PT_PCMU) not in audio[2]:
            log("call: %s offers no PCMU (%s); refusing" % (caller, audio and " ".join(audio[2])))
            self.respond(message, source, 488, "Not Acceptable Here", to_tag=token(),
                         headers=[("Warning", '304 %s "PCMU only"' % self.ip)])
            return

        call = Call(message, source, token())
        self.respond(message, source, 100, "Trying")
        call.rtp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        call.rtp.bind(("0.0.0.0", self.args.rtp_port))
        self.ensure_spare()
        child, self.spare = self.spare, None
        trace = None
        if self.args.trace_dir:
            trace = open(os.path.join(self.args.trace_dir, time.strftime("rtp-%Y%m%d-%H%M%S.txt")), "w")
        call.media = Media(child, call.rtp, (audio[0], audio[1]), self.args.buffer_ms,
                           lead=self.args.lead_blocks, name="call", trace=trace)
        self.call = call
        self.calls += 1
        log("call %d from %s; RTP to %s:%d" % (self.calls, caller, audio[0], audio[1]))
        if self.dte and self.args.dte_result_codes:
            self.dte.ring()
        call.last_response = self.respond(message, source, 180, "Ringing", [("Contact", self.contact)],
                                          to_tag=call.to_tag)

    def answer(self, call: Call) -> None:
        call.answered = True
        call.last_response = self.respond(call.invite, call.source, 200, "OK", self.answer_headers(),
                                          self.answer_sdp(call), call.to_tag)
        now = time.monotonic()
        call.retransmit_at, call.retransmit_interval, call.retransmit_until = now + T1, T1, now + 32.0
        call.media.start()
        log("call: answered")

    def end_call(self, send_bye: bool) -> None:
        call = self.call
        if call is None:
            return
        self.call = None
        if send_bye and call.answered:
            call.cseq += 1
            headers = [("Route", r) for r in call.route]
            headers += [("From", call.local_to), ("To", call.remote_from), ("Call-ID", call.call_id),
                        ("CSeq", "%d BYE" % call.cseq)]
            self.request("BYE", call.remote_target, headers, lambda response: None)
        media = call.media
        media.stop()
        media.ended.wait(1.0)
        log("call: " + media.report())
        status = media.child.close()
        log("call: board exited with status %s after %.0f s" % (status, time.monotonic() - call.started))
        call.rtp.close()
        if media.trace:
            media.trace.close()
        self.ensure_spare()

    # the loop

    def tick(self) -> None:
        now = time.monotonic()
        for branch, t in list(self.transactions.items()):
            if now >= t[3]:
                del self.transactions[branch]
                t[4](None)
            elif now >= t[1]:
                self.send(t[0])
                t[2] = min(t[2] * 2, T2)
                t[1] = now + t[2]
        if now >= self.register_at and not self.quitting:
            self.register()

        call = self.call
        if call is None:
            return
        if not call.answered:
            if call.media.child.ended.is_set():
                log("call: the board exited before answering")
                self.respond(call.invite, call.source, 500, "Server Internal Error", to_tag=call.to_tag)
                self.end_call(send_bye=False)
            elif call.media.child.ready.is_set():
                self.answer(call)
            return
        if call.retransmit_at and now >= call.retransmit_at:
            if now >= call.retransmit_until:
                log("call: no ACK for the 200 OK; hanging up")
                self.end_call(send_bye=True)
                return
            self.send(call.last_response, call.source)
            call.retransmit_interval = min(call.retransmit_interval * 2, T2)
            call.retransmit_at = now + call.retransmit_interval
        media = call.media
        if media.ended.is_set():
            log("call: the board has hung up")
            self.end_call(send_bye=True)
            return
        silent_since = media.last_received or media.started
        if now - silent_since > self.args.rtp_timeout:
            log("call: no RTP for %.0f s; hanging up" % self.args.rtp_timeout)
            self.end_call(send_bye=True)
            return
        if now - call.last_report >= self.args.report_seconds:
            call.last_report = now
            log("call: " + media.report())

    def run(self) -> None:
        log("SIP on %s:%d, server %s:%d" % (self.ip, self.port, *self.server))
        self.ensure_spare()
        while True:
            readable, _, _ = select.select([self.sock], [], [], 0.05)
            if readable:
                try:
                    data, source = self.sock.recvfrom(65535)
                except OSError:
                    data = None
                if data and data.strip():
                    try:
                        self.handle(Message.parse(data), source)
                    except (ValueError, IndexError, AttributeError, KeyError) as error:
                        log("dropped a malformed SIP message from %s:%d: %s" % (*source, error))
            self.tick()
            if self.quitting and not self.transactions:
                break

    def quit(self) -> None:
        if self.quitting:
            return
        self.quitting = True
        log("shutting down")
        self.end_call(send_bye=True)
        if self.registered_until > time.monotonic():
            self.register(expires=0)
        if self.spare:
            self.spare.close(timeout=2.0)
            self.spare = None
        if self.dte:
            self.dte.close()
        # Leave the loop no later than a few seconds from now.
        for t in self.transactions.values():
            t[3] = min(t[3], time.monotonic() + 3.0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--server", required=True, help="SIP server host[:port]")
    parser.add_argument("--user", required=True, help="the number (SIP user) to register")
    parser.add_argument("--password", default=os.environ.get("MICA_SIP_PASSWORD"),
                        help="or MICA_SIP_PASSWORD")
    parser.add_argument("--auth-user", help="digest username, if not the number")
    parser.add_argument("--domain", help="SIP domain (default: the server host)")
    parser.add_argument("--local-ip", help="the address to advertise (default: the route to the server)")
    parser.add_argument("--sip-port", type=int, default=5062)
    parser.add_argument("--rtp-port", type=int, default=0, help="default: any")
    parser.add_argument("--expires", type=int, default=300)
    parser.add_argument("--buffer-ms", type=float, default=40.0, help="the jitter buffer's floor: its least depth, the margin kept against bursts")
    parser.add_argument("--lead-blocks", type=int, default=1,
                        help="blocks the board runs ahead, against a slow block")
    parser.add_argument("--prime-blocks", type=int, default=2,
                        help="idle blocks mica_line primes MICA's receiver with (line delay)")
    parser.add_argument("--rtp-timeout", type=float, default=30.0)
    parser.add_argument("--report-seconds", type=float, default=10.0)
    parser.add_argument("--mica-line", default=os.path.join(ROOT, ".build", "mica_line"))
    parser.add_argument("--map", default=os.path.join(ROOT, "mica-portware-map.bin"))
    parser.add_argument("--capture-dir", help="keep each call's G.711, both directions")
    parser.add_argument("--trace-dir", help="keep each call's RTP arrival and tick timing")
    dte = parser.add_mutually_exclusive_group()
    dte.add_argument("--dte-pty", metavar="LINK",
                     help="the call's data on a pseudo-terminal, LINK a symlink to it")
    dte.add_argument("--dte-tcp", metavar="[HOST:]PORT",
                     help="the call's data on a TCP port, one client at a time (HOST: 127.0.0.1)")
    parser.add_argument("--dte-result-codes", action="store_true",
                        help="RING, CONNECT and NO CARRIER on the DTE")
    args = parser.parse_args()
    if args.password is None:
        parser.error("no password: give --password or set MICA_SIP_PASSWORD")
    for path in (args.mica_line, args.map):
        if not os.path.exists(path):
            parser.error("%s is missing (make -C native builds mica_line)" % path)
    for directory in (args.capture_dir, args.trace_dir):
        if directory:
            os.makedirs(directory, exist_ok=True)

    agent = Agent(args)
    signal.signal(signal.SIGINT, lambda *_: agent.quit())
    signal.signal(signal.SIGTERM, lambda *_: agent.quit())
    agent.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
