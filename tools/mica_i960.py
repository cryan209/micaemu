#!/usr/bin/env python3
"""ctypes binding for the standalone i960 core in native/.

The core is MAME's i960, ported out of the MAME device framework and extended
with the Jx instructions the firmware needs; see native/i960_core.h for what
changed.  This module builds it on demand and presents the board as a set of
mapped regions plus a device callback for everything that is not storage.
"""

from __future__ import annotations

import ctypes
from pathlib import Path
import subprocess
import sys
from typing import Callable

PROJECT_ROOT = Path(__file__).resolve().parent.parent
NATIVE_DIRECTORY = PROJECT_ROOT / "native"
BUILD_DIRECTORY = PROJECT_ROOT / ".build"
LIBRARY = BUILD_DIRECTORY / (
    "libmica_i960.dylib" if sys.platform == "darwin" else "libmica_i960.so"
)
SOURCES = (
    NATIVE_DIRECTORY / "i960_core.cpp",
    NATIVE_DIRECTORY / "i960_capi.cpp",
    NATIVE_DIRECTORY / "i960_core.h",
)

DEVICE_READ = ctypes.CFUNCTYPE(
    ctypes.c_uint32, ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int
)
DEVICE_WRITE = ctypes.CFUNCTYPE(
    None, ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32
)

# Why a run stopped, as mica_i960_run reports it.
STEPS, TRAP, HALT, BREAKPOINT, UNMAPPED = range(5)
STOP_NAMES = {
    STEPS: "steps", TRAP: "trap", HALT: "halt",
    BREAKPOINT: "breakpoint", UNMAPPED: "unmapped",
}


def build_library(*, force: bool = False) -> Path:
    if not force and LIBRARY.exists():
        library_time = LIBRARY.stat().st_mtime_ns
        if all(source.stat().st_mtime_ns <= library_time for source in SOURCES):
            return LIBRARY
    BUILD_DIRECTORY.mkdir(parents=True, exist_ok=True)
    link_flags = ["-dynamiclib"] if sys.platform == "darwin" else ["-shared", "-fPIC"]
    command = [
        "c++", "-std=c++20", "-O2", "-Wall", "-Wextra",
        *link_flags,
        *(str(source) for source in SOURCES[:2]),
        "-o", str(LIBRARY),
    ]
    process = subprocess.run(command, text=True, capture_output=True)
    if process.returncode:
        detail = process.stderr.strip() or process.stdout.strip()
        raise RuntimeError(f"failed to build the i960 library: {detail}")
    return LIBRARY


def _bind(library: ctypes.CDLL) -> ctypes.CDLL:
    signatures = {
        "mica_i960_create": ([], ctypes.c_void_p),
        "mica_i960_destroy": ([ctypes.c_void_p], None),
        "mica_i960_map": (
            [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_char_p, ctypes.c_size_t,
             ctypes.c_int, ctypes.c_char_p, ctypes.c_size_t], ctypes.c_int),
        "mica_i960_set_device_callbacks": (
            [ctypes.c_void_p, DEVICE_READ, DEVICE_WRITE, ctypes.c_void_p], None),
        "mica_i960_reset_at": (
            [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32], None),
        "mica_i960_reset_from_imi": ([ctypes.c_void_p], None),
        "mica_i960_add_breakpoint": ([ctypes.c_void_p, ctypes.c_uint32], None),
        "mica_i960_clear_breakpoints": ([ctypes.c_void_p], None),
        "mica_i960_enable_coverage": (
            [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_size_t], None),
        "mica_i960_read_coverage": (
            [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t], ctypes.c_size_t),
        "mica_i960_run": (
            [ctypes.c_void_p, ctypes.c_uint64, ctypes.POINTER(ctypes.c_uint64)],
            ctypes.c_int),
        "mica_i960_get_ip": ([ctypes.c_void_p], ctypes.c_uint32),
        "mica_i960_set_ip": ([ctypes.c_void_p, ctypes.c_uint32], None),
        "mica_i960_get_reg": ([ctypes.c_void_p, ctypes.c_int], ctypes.c_uint32),
        "mica_i960_set_reg": (
            [ctypes.c_void_p, ctypes.c_int, ctypes.c_uint32], None),
        "mica_i960_get_ac": ([ctypes.c_void_p], ctypes.c_uint32),
        "mica_i960_get_pc": ([ctypes.c_void_p], ctypes.c_uint32),
        "mica_i960_get_instructions": ([ctypes.c_void_p], ctypes.c_uint64),
        "mica_i960_get_cycles": ([ctypes.c_void_p], ctypes.c_uint64),
        "mica_i960_get_trap_address": ([ctypes.c_void_p], ctypes.c_uint32),
        "mica_i960_get_trap_opcode": ([ctypes.c_void_p], ctypes.c_uint32),
        "mica_i960_set_irq_line": (
            [ctypes.c_void_p, ctypes.c_int, ctypes.c_int], None),
        "mica_i960_last_error": (
            [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t], None),
        "mica_i960_read": (
            [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int], ctypes.c_uint32),
        "mica_i960_write": (
            [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32], None),
    }
    for name, (argtypes, restype) in signatures.items():
        function = getattr(library, name)
        function.argtypes = argtypes
        function.restype = restype
    return library


class I960:
    """One i960 and its bus."""

    # Register file indices worth naming.
    PFP, SP, RIP, FP = 0, 1, 2, 31

    def __init__(self) -> None:
        self.library = _bind(ctypes.CDLL(str(build_library())))
        self.handle = self.library.mica_i960_create()
        if not self.handle:
            raise RuntimeError("could not create the i960 core")
        # The callbacks have to outlive the call that installs them.
        self._device_read: DEVICE_READ | None = None
        self._device_write: DEVICE_WRITE | None = None
        self.stop_reason = STEPS

    def close(self) -> None:
        if self.handle:
            self.library.mica_i960_destroy(self.handle)
            self.handle = None

    def __enter__(self) -> "I960":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    # -- the board ---------------------------------------------------------
    def map(self, base: int, contents: bytes | int, *, writable: bool = True) -> None:
        """Back `base` with storage: either bytes, or a size to zero-fill."""
        if isinstance(contents, int):
            data, size = None, contents
        else:
            data, size = bytes(contents), len(contents)
        error = ctypes.create_string_buffer(256)
        if self.library.mica_i960_map(
            self.handle, base, data, size, int(writable), error, len(error)
        ):
            raise RuntimeError(error.value.decode() or "cannot map that region")

    def set_device(
        self,
        read: Callable[[int, int], int],
        write: Callable[[int, int, int], None],
    ) -> None:
        """Handle every access that no mapped region answers."""
        self._device_read = DEVICE_READ(
            lambda _user, address, size: read(address, size) & 0xFFFFFFFF)
        self._device_write = DEVICE_WRITE(
            lambda _user, address, size, data: write(address, size, data))
        self.library.mica_i960_set_device_callbacks(
            self.handle, self._device_read, self._device_write, None)

    # -- running -----------------------------------------------------------
    def reset(self, ip: int, sat: int = 0, prcb: int = 0) -> None:
        self.library.mica_i960_reset_at(self.handle, ip, sat, prcb)

    def reset_from_imi(self) -> None:
        self.library.mica_i960_reset_from_imi(self.handle)

    def run(self, steps: int) -> int:
        executed = ctypes.c_uint64(0)
        self.stop_reason = self.library.mica_i960_run(
            self.handle, steps, ctypes.byref(executed))
        return executed.value

    @property
    def stopped_for(self) -> str:
        return STOP_NAMES.get(self.stop_reason, "unknown")

    def last_error(self) -> str:
        error = ctypes.create_string_buffer(256)
        self.library.mica_i960_last_error(self.handle, error, len(error))
        return error.value.decode()

    def breakpoint(self, address: int) -> None:
        self.library.mica_i960_add_breakpoint(self.handle, address)

    def clear_breakpoints(self) -> None:
        self.library.mica_i960_clear_breakpoints(self.handle)

    def enable_coverage(self, base: int, size: int) -> None:
        self.library.mica_i960_enable_coverage(self.handle, base, size)

    def coverage(self) -> bytes:
        size = 1 << 20
        out = ctypes.create_string_buffer(size)
        got = self.library.mica_i960_read_coverage(self.handle, out, size)
        return out.raw[:got]

    def irq(self, line: int, asserted: bool) -> None:
        self.library.mica_i960_set_irq_line(self.handle, line, int(asserted))

    # -- state -------------------------------------------------------------
    @property
    def ip(self) -> int:
        return self.library.mica_i960_get_ip(self.handle)

    @ip.setter
    def ip(self, value: int) -> None:
        self.library.mica_i960_set_ip(self.handle, value)

    def reg(self, index: int) -> int:
        return self.library.mica_i960_get_reg(self.handle, index)

    def set_reg(self, index: int, value: int) -> None:
        self.library.mica_i960_set_reg(self.handle, index, value)

    def g(self, index: int) -> int:
        """Global register g0..g15, which are r16..r31 in the flat file."""
        return self.reg(16 + index)

    @property
    def ac(self) -> int:
        return self.library.mica_i960_get_ac(self.handle)

    @property
    def pc(self) -> int:
        return self.library.mica_i960_get_pc(self.handle)

    @property
    def instructions(self) -> int:
        return self.library.mica_i960_get_instructions(self.handle)

    @property
    def cycles(self) -> int:
        return self.library.mica_i960_get_cycles(self.handle)

    @property
    def trap_address(self) -> int:
        return self.library.mica_i960_get_trap_address(self.handle)

    @property
    def trap_opcode(self) -> int:
        return self.library.mica_i960_get_trap_opcode(self.handle)

    # -- memory ------------------------------------------------------------
    def read(self, address: int, size: int = 4) -> int:
        return self.library.mica_i960_read(self.handle, address, size)

    def write(self, address: int, value: int, size: int = 4) -> None:
        self.library.mica_i960_write(self.handle, address, size, value)


if __name__ == "__main__":
    print(build_library())
