#!/usr/bin/env python3
"""Find a repeated K56flex downstream training report in raw G.711."""

import argparse
import json
from pathlib import Path


REPORTS = (0x8990, 0x89B0)
REPORT_BITS = 16
HISTORY_BITS = 23
REPEATED_BITS = 2 * REPORT_BITS


def find_report(samples):
    """Require three repeated report words after the descrambler has synchronized."""
    reports = {word: word for word in REPORTS}
    reports.update({word ^ 0xFFFF: word for word in REPORTS})
    signs = [0, 0]
    decoded = [0, 0]
    repeats = [0, 0]
    for sample_index, code in enumerate(samples):
        parity = sample_index % 2
        sign = int(code < 0x80)
        history = signs[parity]
        bit = sign ^ ((history >> 4) & 1) ^ ((history >> 22) & 1)
        signs[parity] = ((history << 1) | sign) & 0x7FFFFF
        previous = decoded[parity]
        repeats[parity] = repeats[parity] + 1 if bit == (previous & 1) else 0
        decoded[parity] = word = (previous >> 1) | (bit << 15)
        if sample_index < 2 * (HISTORY_BITS + 3 * REPORT_BITS - 1):
            continue
        if repeats[parity] >= REPEATED_BITS and word in reports:
            return dict(report=f'{reports[word]:04X}', detected_at_sample=sample_index,
                        detected_at_seconds=sample_index / 8000,
                        symbol_parity=parity, complemented=word != reports[word])
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--single-lane', action='store_true',
                        help='read one octet per sample instead of MICA’s interleaved two-channel output')
    args = parser.parse_args()
    capture = args.capture.read_bytes()
    if not args.single_lane and len(capture) % 2:
        parser.error('interleaved MICA capture ends within a sample')
    samples = capture if args.single_lane else capture[::2]
    report = find_report(samples)
    print(json.dumps(dict(capture=str(args.capture), samples=len(samples), result=report), indent=2))
    return 0 if report else 1


if __name__ == '__main__':
    raise SystemExit(main())
