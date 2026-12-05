#!/usr/bin/env python3
"""Self-test for the ported i960 core.

Each case assembles a few instructions, runs them to a `halt`, and checks the
registers or memory afterwards.  The point is the parts of the port that are
not MAME's: the Jx conditional and bit-field instructions, the byte and short
compares, the atomics, and the harness bus.  A handful of MAME's own opcodes
are covered too, as a check that the transformation out of the device
framework did not break the register-frame handling.
"""

from __future__ import annotations

from pathlib import Path
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mica_i960 import I960, TRAP, UNMAPPED, HALT  # noqa: E402

RAM = 0x1000        # where every test program is loaded
SCRATCH = 0x8000    # data the programs read and write

HALT_OPCODE = 0x65D


def reg(opcode12: int, src1: int, src2: int, dst: int,
        m1: bool = False, m2: bool = False, m3: bool = False) -> int:
    """REG format: two sources and a destination, each register or literal."""
    return ((opcode12 >> 4) << 24 | (dst & 0x1F) << 19 | (src2 & 0x1F) << 14
            | int(m3) << 13 | int(m2) << 12 | int(m1) << 11
            | (opcode12 & 0xF) << 7 | (src1 & 0x1F))


def lit(opcode12: int, src1: int, src2: int, dst: int, *, m2: bool = False) -> int:
    """The same, with src1 as a literal 0..31."""
    return reg(opcode12, src1, src2, dst, m1=True, m2=m2)


def lda(dst: int, offset: int, abase: int | None = None) -> int:
    """MEMA lda: a small constant, or abase plus one."""
    word = 0x8C << 24 | (dst & 0x1F) << 19 | (offset & 0xFFF)
    if abase is not None:
        word |= 1 << 13 | (abase & 0x1F) << 14
    return word


def mem(opcode: int, dst: int, offset: int, abase: int | None = None) -> int:
    word = opcode << 24 | (dst & 0x1F) << 19 | (offset & 0xFFF)
    if abase is not None:
        word |= 1 << 13 | (abase & 0x1F) << 14
    return word


def ctrl(opcode: int, displacement: int) -> int:
    """CTRL format: b, call and friends, with a word-aligned displacement."""
    return opcode << 24 | (displacement & 0x00FFFFFC)


# Register numbers. r0..r15 are local, g0..g15 are r16..r31.
def g(index: int) -> int:
    return 16 + index


def run(program: list[int], *, steps: int = 1000, scratch: bytes = b"",
        device: dict | None = None) -> I960:
    """Load a program at RAM, run it, and hand back the stopped machine."""
    cpu = I960()
    image = b"".join(struct.pack("<I", word) for word in program)
    cpu.map(RAM, image + bytes(0x1000 - len(image)))
    cpu.map(SCRATCH, (scratch + bytes(0x1000))[:0x1000])
    # A stack well away from both, so call frames have somewhere to spill.
    cpu.map(0x20000, 0x4000)
    if device is not None:
        cpu.set_device(
            lambda address, size: device.get(address, 0),
            lambda address, size, data: device.__setitem__(address, data),
        )
    cpu.reset(RAM)
    cpu.set_reg(I960.SP, 0x20040)
    cpu.set_reg(I960.FP, 0x20000)
    cpu.run(steps)
    return cpu


FAILURES: list[str] = []


def check(name: str, got: int, want: int) -> None:
    if got != want:
        FAILURES.append(f"{name}: got {got:#010x}, want {want:#010x}")
    print(f"{'ok  ' if got == want else 'FAIL'} {name:<44} {got:#010x}")


def test_conditional_select() -> None:
    # cmpi 5, 7 sets "less"; sele then has to choose src1, and sell src2.
    cpu = run([
        lda(g(0), 5),
        lda(g(1), 7),
        reg(0x5A1, g(0), g(1), 0),          # cmpi g0, g1  -> AC = less
        lda(g(2), 0x11),
        lda(g(3), 0x22),
        reg(0x7A4, g(2), g(3), g(4)),       # sele  g2, g3, g4  (not taken)
        reg(0x7C4, g(2), g(3), g(5)),       # sell  g2, g3, g5  (taken)
        reg(HALT_OPCODE, 0, 0, 0),
    ])
    check("sele takes src1 when the condition fails", cpu.g(4), 0x11)
    check("sell takes src2 when the condition holds", cpu.g(5), 0x22)
    cpu.close()


def test_conditional_arithmetic() -> None:
    # cmpi 7, 7 sets "equal": addoe must fire, addol must not.
    cpu = run([
        lda(g(0), 7),
        reg(0x5A1, g(0), g(0), 0),          # cmpi g0, g0 -> AC = equal
        lda(g(1), 0x40),
        lda(g(2), 0x40),
        lit(0x7A0, 3, g(1), g(1)),          # addoe 3, g1, g1  (taken)
        lit(0x7C0, 3, g(2), g(2)),          # addol 3, g2, g2  (not taken)
        reg(HALT_OPCODE, 0, 0, 0),
    ])
    check("addoe adds when equal", cpu.g(1), 0x43)
    check("addol leaves the destination alone", cpu.g(2), 0x40)
    cpu.close()


def test_byte_and_short_compares() -> None:
    # 0x80 as a byte is -128 signed but 128 unsigned, so cmpib and cmpob have
    # to disagree about it.  test<cc> leaves 1 in its destination when the
    # condition holds; its opcodes are 0x20..0x27 in the top byte.
    def test_op(top: int, dst: int) -> int:
        return top << 24 | (dst & 0x1F) << 19

    cpu = run([
        lda(g(0), 0x080),
        lda(g(1), 0x001),
        reg(0x595, g(0), g(1), 0),          # cmpib: signed, -128 < 1
        test_op(0x24, g(2)),                # testl g2
        reg(0x594, g(0), g(1), 0),          # cmpob: unsigned, 128 > 1
        test_op(0x21, g(3)),                # testg g3
        reg(HALT_OPCODE, 0, 0, 0),
    ])
    check("cmpib treats 0x80 as negative", cpu.g(2), 1)
    check("cmpob treats 0x80 as positive", cpu.g(3), 1)
    cpu.close()


def test_bit_field_instructions() -> None:
    cpu = run([
        lda(g(0), 0x123),
        reg(0x5AD, g(0), 0, g(1)),          # bswap g0, g1
        lda(g(2), 0xF0),
        lit(0x651, 4, 4, g(2), m2=True),    # extract 4, 4, g2  -> (0xf0>>4)&0xf
        lda(g(3), 0x0F),
        lit(0x650, 8, g(3), g(3)),          # modify 8, g3, g3
        reg(HALT_OPCODE, 0, 0, 0),
    ])
    check("bswap reverses the byte order", cpu.g(1), 0x23010000)
    check("extract pulls out the field", cpu.g(2), 0x0F)
    # modify mask=8: take bit 3 from src2 (0x0f) and the rest from the old dst.
    check("modify merges under the mask", cpu.g(3), 0x0F)
    cpu.close()


def test_eshro() -> None:
    # eshro shifts a 64-bit pair right; the pair is g2:g3, so the result takes
    # the low bits of g3 into the top of the answer.
    cpu = run([
        lda(g(2), 0x000),
        lda(g(3), 0x001),
        lit(0x5D8, 16, g(2), g(4)),         # eshro 16, g2, g4
        reg(HALT_OPCODE, 0, 0, 0),
    ])
    check("eshro shifts across the register pair", cpu.g(4), 0x00010000)
    cpu.close()


def test_atomics() -> None:
    # atadd takes the address in src1, the addend in src2, and leaves the old
    # value in the destination.
    cpu = run([
        lda(g(0), SCRATCH & 0xFFF),
        lda(g(1), (SCRATCH >> 12) & 0xFFF),
        lit(0x59C, 12, g(1), g(1)),
        reg(0x590, g(0), g(1), g(0)),       # g0 = SCRATCH
        lda(g(3), 5),
        reg(0x612, g(0), g(3), g(2)),       # atadd g0, g3, g2
        reg(HALT_OPCODE, 0, 0, 0),
    ], scratch=struct.pack("<I", 0x100))
    check("atadd returns the old value", cpu.g(2), 0x100)
    check("atadd stores the sum", cpu.read(SCRATCH), 0x105)
    cpu.close()


def test_call_and_return() -> None:
    # call forward over a marker, set a register, return, and check that both
    # the callee's write and the caller's frame survived.
    program = [
        lda(g(0), 0x11),
        ctrl(0x09, 3 * 4),                  # call +3 words
        lda(g(2), 0x33),
        reg(HALT_OPCODE, 0, 0, 0),
        lda(g(1), 0x22),                    # the callee
        ctrl(0x0A, 0),                      # ret
    ]
    cpu = run(program)
    check("the callee ran", cpu.g(1), 0x22)
    check("the caller resumed after the call", cpu.g(2), 0x33)
    check("the caller's register survived the frame", cpu.g(0), 0x11)
    cpu.close()


def test_load_and_store() -> None:
    cpu = run([
        lda(g(0), SCRATCH & 0xFFF),
        lda(g(1), (SCRATCH >> 12) & 0xFFF),
        lit(0x59C, 12, g(1), g(1)),
        reg(0x590, g(0), g(1), g(0)),       # g0 = SCRATCH
        mem(0x90, g(2), 0, g(0)),           # ld  (g0), g2
        lda(g(3), 0x77),
        mem(0x92, g(3), 4, g(0)),           # st  g3, 4(g0)
        mem(0xC0, g(4), 8, g(0)),           # ldib 8(g0), g4  - sign extended
        reg(HALT_OPCODE, 0, 0, 0),
    ], scratch=struct.pack("<I", 0xDEADBEEF) + bytes(4) + bytes([0xFF]))
    check("ld reads a dword", cpu.g(2), 0xDEADBEEF)
    check("st writes a dword", cpu.read(SCRATCH + 4), 0x77)
    check("ldib sign-extends a byte", cpu.g(4), 0xFFFFFFFF)
    cpu.close()


def test_device_callback() -> None:
    # Anything not backed by storage goes to the device hook, which is where
    # the ASIC will live.
    device = {0x800014: 0}
    cpu = run([
        lda(g(0), 0x800),
        lit(0x59C, 12, g(0), g(0)),         # g0 = 0x800000
        mem(0x90, g(1), 0x014, g(0)),       # ld 0x14(g0), g1
        lda(g(2), 0x40),
        mem(0x92, g(2), 0x000, g(0)),       # st g2, (g0)
        reg(HALT_OPCODE, 0, 0, 0),
    ], device={0x800014: 0xABCD, 0x800000: 0})
    check("a device read reaches the hook", cpu.g(1), 0xABCD)
    cpu.close()


def test_unmapped_access_stops() -> None:
    cpu = run([
        lda(g(0), 0x700),
        lit(0x59C, 12, g(0), g(0)),         # g0 = 0x700000, nothing there
        mem(0x90, g(1), 0, g(0)),
        reg(HALT_OPCODE, 0, 0, 0),
    ])
    check("an unmapped access stops the run", cpu.stop_reason, UNMAPPED)
    print(f"     reported: {cpu.last_error()}")
    cpu.close()


def test_floating_point_traps() -> None:
    # addr, which a JD does not have.
    cpu = run([reg(0x78F, g(0), g(1), g(2)), reg(HALT_OPCODE, 0, 0, 0)])
    check("an FP opcode traps", cpu.stop_reason, TRAP)
    print(f"     reported: {cpu.last_error()}")
    cpu.close()


def test_halt_reports_itself() -> None:
    cpu = run([reg(HALT_OPCODE, 0, 0, 0)])
    check("halt stops the run", cpu.stop_reason, HALT)
    cpu.close()


def main() -> int:
    for name, function in sorted(globals().items()):
        if name.startswith("test_") and callable(function):
            function()
    if FAILURES:
        print(f"\n{len(FAILURES)} failure(s):")
        for failure in FAILURES:
            print(f"  {failure}")
        return 1
    print("\nall i960 core checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
