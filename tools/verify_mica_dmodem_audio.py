#!/usr/bin/env python3
"""Compare MICA's PCMU taps with the 8 kHz wire recorded by D-Modem.

Compare decoded sample values so the two µ-law encodings of zero are equal.
The wire WAV is taken before the simulated caller's analogue codec.
"""

import argparse
from array import array
import json
from pathlib import Path
import sys
import wave

from g711_pcmu import ULAW_TO_LINEAR


def compare(octets, wire, offset):
    """Compare a capture to the overlapping wire samples at a fixed offset."""
    first = max(0, -offset)
    last = min(len(octets), len(wire) - offset)
    mismatches = 0
    first_mismatch = None
    for i in range(first, last):
        if ULAW_TO_LINEAR[octets[i]] != wire[i + offset]:
            mismatches += 1
            if first_mismatch is None:
                first_mismatch = i
    return dict(wire_offset_samples=offset, compared_samples=max(0, last - first),
                mismatches=mismatches, first_mismatch_capture_sample=first_mismatch)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('wire', type=Path, help='stereo file recorded with D-Modem WAV')
    parser.add_argument('prefix', type=Path, help='MICA_CAPTURE_PREFIX used for the same call')
    parser.add_argument('--downstream-offset', type=int, default=320,
                        help='wire index of the first MICA output sample, default 320')
    parser.add_argument('--upstream-offset', type=int, default=0,
                        help='wire index of the first caller sample delivered to MICA, default 0')
    args = parser.parse_args()
    with wave.open(str(args.wire)) as recording:
        if (recording.getnchannels(), recording.getsampwidth(), recording.getframerate()) != (2, 2, 8000):
            parser.error('D-Modem wire recording must be stereo PCM16 at 8 kHz')
        wire = array('h', recording.readframes(recording.getnframes()))
    if sys.byteorder != 'little':
        wire.byteswap()

    mica = Path(f'{args.prefix}.mica.g711').read_bytes()
    caller = Path(f'{args.prefix}.caller.g711').read_bytes()
    if len(mica) % 2:
        parser.error('interleaved MICA capture ends within a sample')
    results = dict(downstream=compare(mica[::2], wire[1::2], args.downstream_offset),
                   upstream=compare(caller, wire[::2], args.upstream_offset))
    passed = all(item['compared_samples'] and item['mismatches'] == 0 for item in results.values())
    print(json.dumps(dict(wire_samples_match=passed, **results), indent=2))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
