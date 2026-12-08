"""G.711 µ-law sample conversions for the D-Modem audio adapter."""

BLOCK_OCTETS = 160


def _ulaw_decode(code: int) -> int:
    code = ~code & 0xFF
    magnitude = (((code & 0x0F) << 3) + 0x84) << ((code >> 4) & 7)
    return (0x84 - magnitude) if code & 0x80 else (magnitude - 0x84)


def _ulaw_encode(sample: int) -> int:
    sign = 0x80 if sample < 0 else 0
    magnitude = min(-sample if sign else sample, 32635) + 0x84
    exponent = max(magnitude.bit_length() - 8, 0)
    return ~(sign | (exponent << 4) | ((magnitude >> (exponent + 3)) & 0x0F)) & 0xFF


ULAW_TO_LINEAR = [_ulaw_decode(code) for code in range(256)]
LINEAR_TO_ULAW = bytes(_ulaw_encode(sample - 32768) for sample in range(65536))
