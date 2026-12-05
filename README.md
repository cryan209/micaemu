# MicaEmu

An experimental emulator for Cisco's MICA dial-up modem module. The board
model runs the i960JD controller and TMS320C53 DSP firmware and can exchange
G.711 µ-law audio through the command line or a SIP/RTP gateway.

This is a work in progress, not a drop-in modem bank. The SIP gateway handles
one call at a time. Modem interoperability and real-time performance depend
on the caller, host, and network. Use it on a trusted lab network.

**No Cisco IOS, Portware, DSP ROM images, disassembly, or call captures are
included.** Supply your own lawfully obtained IOS image to run the board.

## Build and smoke test

You'll need Python 3.10 or newer, a C++20 compiler and Make. The i960 smoke
test below uses synthetic instructions and needs neither firmware nor
CourierEmu.

```sh
python3 tools/i960_selftest.py
```

For the complete board, place the public CourierEmu source next to this
checkout. MicaEmu uses its native C5x interpreter, not its modem images:

```sh
git clone --filter=blob:none --no-checkout https://github.com/cryan209/courier-emu.git ../courier-emu
git -C ../courier-emu sparse-checkout set --no-cone '/native/' '/tools/c5x_disasm.py'
git -C ../courier-emu checkout --detach e84e32416791c7911b32769e730d30f00bb824a7
make -C native
```

Use `make -C native COURIER_EMU=/absolute/path/to/courier-emu` if your copy
is elsewhere.

## Extract Portware locally

The extractor defaults to the object offset for
`c3620-a3jk8s-mz.122-26c.image` (SHA-256:
`bfe627d6b990c20f2aa818c916844228d79adfc925a8a8d14b639efed1dfbb95`).
Other IOS builds have not been verified. From the repository root:

```sh
python3 tools/pw_extract.py /path/to/c3620-a3jk8s-mz.122-26c.image -o mica-portware-map.bin
python3 tools/mica_i960_boot.py --host
```

Keep the generated map and any extracted DSP images local. The native board
loads the DSP program from the Portware map at runtime; there is no separate
DSP image to install.

## Try a call

`.build/mica_line` exchanges 160-byte PCMU frames over stdin/stdout or
with a peer command after `--`. See the included `tools/g711_replay_peer.py`
for a peer that plays a local recording.

To answer calls from a lab PBX, create a dedicated SIP extension that
negotiates PCMU (Asterisk calls it `ulaw`). Set `MICA_SIP_PASSWORD` in
your environment, then run:

```sh
python3 tools/mica_sip.py --server pbx.example.test --user 5000
```

Use `--dte-pty` or `--dte-tcp` to expose the modem's data interface, and
`--map` to load a local map from elsewhere. Before exposing any service,
review the options and restrict access to trusted devices.

## Credits and notices

The standalone i960 core is adapted from MAME's i960 implementation by
Farfetch'd and R. Belmont. Its BSD 3-Clause notice is in
[`native/LICENSE`](native/LICENSE). CourierEmu is a separate dependency
with its own notices. Cisco and MICA identify the hardware and firmware
being emulated; this project is not affiliated with Cisco.
