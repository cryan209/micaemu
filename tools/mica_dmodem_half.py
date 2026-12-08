#!/usr/bin/env python3
"""Run mica_line as the answering end of a D-Modem interop_call.

Use PROTO_B='' and NET=<caller rate>:8000:ulaw. The harness sends ATZ
and ATA on the reported PTY. After ATA the PTY is owned by mica_line.
The line on fd 3/4 is native-endian PCM16, with one sample out per sample in.
Set MICA_CAPTURE_PREFIX to retain both directions of the PCMU stream.
"""
import argparse
from array import array
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import tty

from g711_pcmu import BLOCK_OCTETS, LINEAR_TO_ULAW, ULAW_TO_LINEAR


ROOT = Path(__file__).resolve().parents[1]
SAMPLE_OCTETS = array('h').itemsize


def read_samples(line, limit):
    raw = line.read1(limit)
    if len(raw) % SAMPLE_OCTETS:
        raw += line.read(1)
        if len(raw) % SAMPLE_OCTETS:
            raise RuntimeError('D-Modem closed the audio stream within a PCM16 sample')
    return raw


def wait_for_answer(master, line_in, line_out):
    pending = bytearray()
    while True:
        ready, _, _ = select.select([master, line_in], [], [])
        if master in ready:
            pending.extend(os.read(master, 256).replace(b'\n', b''))
            while b'\r' in pending:
                command, _, remaining = pending.partition(b'\r')
                pending = remaining
                command = command.strip().upper()
                if command == b'ATA':
                    return True
                if command:
                    result = b'OK' if command in (b'AT', b'ATZ') else b'ERROR'
                    os.write(master, b'\r\n' + result + b'\r\n')
        if line_in in ready:
            samples = read_samples(line_in, BLOCK_OCTETS * SAMPLE_OCTETS)
            if not samples:
                return False
            line_out.write(bytes(len(samples)))
            line_out.flush()


def exchange(board, line_in, line_out):
    sent = b''
    received = bytearray()
    while True:
        if not sent:
            if received:
                board.stdin.write(received)
                board.stdin.flush()
                received.clear()
            audio = board.stdout.read(BLOCK_OCTETS)
            if len(audio) != BLOCK_OCTETS:
                raise RuntimeError('mica_line closed its audio stream')
            sent = array('h', (ULAW_TO_LINEAR[code] for code in audio)).tobytes()

        # netsim can wait for a reply after fewer than MICA's 160 samples.
        raw = read_samples(line_in, len(sent))
        if not raw:
            return
        samples = array('h')
        samples.frombytes(raw)
        received.extend(LINEAR_TO_ULAW[sample + 32768] for sample in samples)
        line_out.write(sent[:len(raw)])
        line_out.flush()
        sent = sent[len(raw):]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--debug', help=argparse.SUPPRESS)
    parser.parse_args()
    net = os.environ.get('NET', '8000:8000:ulaw').split(':')
    if len(net) != 3 or net[1:] != ['8000', 'ulaw']:
        parser.error('mica_line requires NET=<caller rate>:8000:ulaw')
    board_path = Path(os.environ.get('MICA_LINE', ROOT / '.build/mica_line')).resolve()
    firmware = Path(os.environ.get('MICA_MAP', ROOT / 'mica-portware-map.bin')).resolve()
    master, slave = pty.openpty()
    try:
        tty.setraw(slave)
        print(f'created mica: {os.ttyname(slave)}', flush=True)
        with os.fdopen(3, 'rb') as line_in, os.fdopen(4, 'wb') as line_out:
            if not wait_for_answer(master, line_in, line_out):
                return 0
            command = [str(board_path), '--map', str(firmware), '--seconds', '0',
                       '--dte-fd', str(master), '--dte-result-codes']
            capture = os.environ.get('MICA_CAPTURE_PREFIX')
            if capture:
                command.extend(['--capture', f'{capture}.mica.g711',
                                '--capture-peer', f'{capture}.caller.g711'])
            with subprocess.Popen(command,
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  pass_fds=(master,)) as board:
                try:
                    exchange(board, line_in, line_out)
                finally:
                    board.stdin.close()
                return board.wait()
    finally:
        os.close(master)
        os.close(slave)


def stop(_signal, _frame):
    raise SystemExit(0)


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, stop)
    raise SystemExit(main())
