# D-Modem interoperability with MICA

## D-Modem caller matrix

On 8 December 2026, twelve D-Modem `eceac3b` caller configurations were run
against a fresh Linux build of `mica_line`. The adapter at
[`tools/mica_dmodem_half.py`](../tools/mica_dmodem_half.py) uses D-Modem's
8 kHz µ-law digital endpoint and the emulator's normal DTE interface. Each
passing row delivered 7,340 exact bytes to the caller and 7,780 exact bytes
to MICA. The received files were compared with the corresponding sent files.

| Caller configuration | Result against MICA |
| --- | --- |
| Open D-Modem, K56flex requested | V.34 at 21,600 bit/s after V.8bis fallback. Exact duplex. |
| Agere, Broadcom, ESS, Intel, V.90 requested | Each reported `CONNECT 33600`. Exact duplex. |
| HSF and PCTel, V.90 requested | Each reported the DTE rate `CONNECT 115200`. Exact duplex. The line modulation and rates remain unverified in these two rows. |
| Courier V.32bis and V.22bis | 14,400 and 2,400 bit/s respectively, both with ARQ. Exact duplex. |
| SmartLink, V.90 requested | `NO CARRIER` at 16.3 s. It decoded INFO1d and began Phase 3. MICA was still in `LINK`. |
| Motorola SM56, K56flex and V.90 requested in separate calls | Both returned `NO CARRIER` at 35.0 s. MICA reached `TERMINATING` at 25.2 s. |

The Open D-Modem caller was also run with its own answerer on the same
9,600-to-8,000 Hz µ-law bearer. It negotiated 56,000 downstream / 31,200
upstream and transferred 5,872 and 6,224 exact bytes. Against MICA it logged
`V.8bis CL: no K56flex, V.8`. Both CLs decoded from the wire. The relevant
octets, including the message identifier and excluding the FCS, are:

```text
D-Modem  12 C9 80 80 80    07 B5 02 00 94 81 83 E1
MICA     12 C9 80 80 81 C2 09 B5 02 00 94 81 83 42 46 C0
```

D-Modem's `k8_msg_k56()` skips four bit-7-terminated parameter groups before
reading the nonstandard block length. On MICA's CL it reads `C2` as that
length, then rejects the overrun before checking the `B5 02` block. On its
own CL the same position contains `07`. This accounts for the observed
fallback before K56flex training.

On the SM56 K56flex call, the SM56 sent MS with a `09`-octet nonstandard
block and MICA returned ACK(1) at 4.867 s. The failure was later than the
V.8bis exchange. The same SM56 caller negotiated K56flex at 44,000 downstream /
31,200 upstream against D-Modem's answerer and transferred 4,771 and 5,057
exact bytes.

Separate controls passed against the rebuilt MICA. The v90modem caller
negotiated 52,000/31,200 and 60,000/31,200 and transferred 8,192 bytes in
each direction in both calls. The independent native Rockwell HSF caller
used its original AT/VCOMM path and reported K56flex at 52,000/31,200 with
LAPM. Its 75-second MICA call delivered 8,192 binary bytes in each direction.
The separately run v90modem WebAssembly suite passed all 17 K56flex
engine-pair rows. That suite exercises the bundled v90modem engine at both
ends of its simulated line.

### Fixed-mode Motorola SM56 and SmartLink

With `AT+MS=K56FLEX,0`, the stock SM56 completed two consecutive calls
against MICA at **44,000 downstream / 28,800 upstream**. Each call transferred
7,340 exact bytes to the caller and 7,780 exact bytes to MICA. The caller
reported `CONNECT 44000/LAPM/V42BIS`. The live MICA board entered `STEADY`
at 21.10 s. Replaying the captured upstream PCMU through `mica_trace` gives
mapper index `0019` at C53 PC `15DA` (44,000 bit/s) and the upstream mapping
frame `0048` at PC `4734` (72 bits per 2.5 ms, or 28,800 bit/s). Both
replays had zero watchdogs. Payload was compared on the live calls.

The failed SM56 automode call and the fixed-mode call both received V.8bis
`ACK(1)` at 4.867 s. The following V.8 JM in the failed call advertised V.90
along with V.34 and lower modes (`C1 65 13 94 27 0D`). The fixed-mode JM
advertised only V.34 (`C1 45`), after which MICA used its K56flex path.

```sh
out=$(mktemp -d /tmp/mica-sm56.XXXXXX)
NET=8000:8000:ulaw NET_LOOP=0.45 DSP_G711=ulaw NETSIM="$PWD/netsim" \
  PROTO_B='' STREAM=10 LOG_DIR="$out" MICA_CAPTURE_PREFIX="$out/codec" \
  ./interop_call ./half_sm56 /path/to/MicaEmu/tools/mica_dmodem_half.py \
  'ATX3;AT+MS=K56FLEX,0'
cmp "$out/wantA" "$out/gotA"
cmp "$out/wantB" "$out/gotB"
```

SM56 `AT+MS=V34,0` and SmartLink `AT+MS=34` also connected at 33,600 bit/s
and transferred the same exact byte counts. The SmartLink V.90 failure
reproduced at 16.3 s with the rig's `NET_FLOOR=3` setting.

### Open D-Modem caller after the capability list

A temporary build recognized the compact CL in the caller's V.8bis state.
Both the stock short MS and a matching compact MS elicited `ACK(1)` and a
K56flex INFO1a from MICA. The patched caller still negotiated 56,000/31,200
and transferred exact duplex payload against D-Modem's stock answerer. Its
ordinary V.8bis path was exercised in that control.

Against MICA, D-Modem reported a `0x2a` robbed-bit mask and decoded `Js`
as `FFFF`. Turning off robbed-bit detection with `DSP_K56_NORBS=1` left
`Js` at `FFFF`. The native PCMU capture of that call matched the recovered
v90modem MICA generator codeword for codeword from the initial silence
through the first 192 samples of the `89B0` report. The same reference
matched the successful native HSF call. The three probes were 16,368,
8,448 and **16,392** codewords long. D-Modem's receiver expects 8,448 in its
corresponding third segment, placing its original `Js` check 7,944 samples
earlier than the observed MICA boundary.

Extending the D-Modem receiver's third segment by those 7,944 samples
advanced MICA to `TRAINUP`. D-Modem still reported `0FFF` with disagreeing
subsequent bits, both with and without robbed-bit detection, and the calls
ended in `NO CARRIER`. The duration change alone therefore leaves a report
decoding and later training mismatch. The parser and timing changes were
tested in isolated D-Modem builds. The MICA firmware and lab checkout did
not receive either change.

### Open D-Modem report acquisition

The capture verifier [`tools/verify_k56flex_jd_capture.py`](../tools/verify_k56flex_jd_capture.py)
scans both symbol parities, lets the 23-bit descrambler history fill, and
requires three copies of a recognized report. On MICA's captured output it
identified `89B0` at sample 121602 in the failed Open D-Modem timing control
and sample 118231 in the successful fixed-mode SM56 call. It also accepted
both report words with either polarity and symbol parity in generated
controls. Two copies, continuous marks, and seeded random octets produced
no detection.

An isolated Open D-Modem build applied the same repetition check to the
live signal after the corrected probe duration. Both equalized and
interpolated input detected `89B0`. Replaying their caller PCMU through
MICA captured its original report collector at PC `1D87` with `8F27=89B0`
and `8F28=0000` at 16.104750 s. The board posted status `0800` for upstream
acquisition and `0400` for the accepted report. MICA sent its second
identification sequence at 16.109500 s. The experimental caller was still
waiting for the stock D-Modem TRN2A detector before sending J′. It timed out,
and MICA never posted `1000` for the upstream terminator in these runs.

Triggering J′ on the first downstream silence was also too early. The
receiver sees that transition when MICA posts `0800` for the preamble, while
MICA is still waiting for the caller's repeated report. In three controls the
caller sent J′ at the start of that report sequence. MICA posted `0800` at
15.345625 s in all three, and none posted `0400` or emitted the second
identification. These calls compared bare `899F` with the extension byte
followed by `899F`, and compared 2,048 and 9,614 following TRN symbols in the
extended case.

In all three delayed controls, MICA again accepted the upstream report at
16.104750 s. An instruction capture at PC `1DE9` shows why a 768-symbol
hold of the caller's report was too late. By the time the bare and extended
J′ waveforms diverged from the repeated report at about 16.305 s, the last
firmware comparison was at 16.308750 s. All observed windows in that final
interval still contain parts of the repeated report. In the fixed-mode SM56
reference, the same comparator reads `899F` at 17.115875 s, 169.5 ms after
its report acceptance, and MICA subsequently posts `1000`.

### Open D-Modem terminator and parameter exchange

Three shorter report holds placed the terminator inside the observed
firmware window. The isolated caller followed J′ with 9,614 TRN symbols.
All three calls reached MICA's original `1000` and `2000` status writes.

| Caller holds the repeated report for | J′ format | MICA sees `899F` | Status `1000` | Status `2000` |
| ---: | --- | ---: | ---: | ---: |
| 384 symbols | Bare | 16.206625 s | 17.486250 s | 19.232125 s |
| 512 symbols | `899F` followed by the extension byte, preserving the report's record phase | 16.247375 s | 17.528125 s | 19.274250 s |
| 640 symbols | Bare | 16.289250 s | 17.568750 s | 19.314625 s |

The Open D-Modem caller still logged `no MP from the digital modem`. The
existing v90modem K56flex receiver, replaying MICA's downstream codec captures,
decoded a CRC-valid first parameter record at 17.740 s in all three calls.
It decoded a CRC-valid final record at 19.280, 19.320, and 19.360 s
respectively. Both records carried upstream code 13 and downstream field
15. These are decoded parameter fields. The calls returned `NO CARRIER`
before MICA posted `4000`, and neither side transferred payload. The next
interoperability boundary is the Open D-Modem caller's reception of MICA's
downstream parameter records and subsequent upstream acknowledgement.

### Harness transport and long MP records

[`tools/verify_mica_dmodem_audio.py`](../tools/verify_mica_dmodem_audio.py)
compares the adapter's PCMU captures with the stereo pre-codec wire
recording from D-Modem. There were zero changed sample values in the
default-resampler call across 697,280 downstream and 697,600 upstream
samples. The measured offsets were 320 samples downstream and zero
upstream. The alternate `NET_PLAIN=1` call also matched across 671,280
downstream and 671,520 upstream samples, but failed earlier in training.
The stock 9,600 Hz caller and stock answerer passed the same harness at
56,000/31,200 with 6,606 and 7,002 exact bytes. A separate experimental
8 kHz caller run was inconclusive as a K56flex control. The stock-answerer
call fell back to 14,400 bit/s, and the MICA call ended in `NO CARRIER`.

In the default-resampler MICA call, `MODEM_REC` captured the samples
actually passed into the 9,600 Hz caller. After conversion to 8 kHz for
offline replay, the v90modem receiver decoded both MICA parameter records
with valid CRCs. The recovered records set the long/type-1 bit. Applying
D-Modem's CRC routine to those exact bits passed at bit 171 in both
records and failed at bit 69 in both. D-Modem's stock K56flex receiver had
an 88-bit window and always called `V34Mp::parse` with length 88.

An isolated receiver allowing a 188-bit window accepted the live MICA
final MP with CRC valid and `ack=1`. It decoded upstream code 13 and
downstream code 15, then stopped at `no common data rate`. The same build
still passed the stock answerer at 56,000/31,200 with 5,505 and 5,835
exact bytes. The 188-bit change was tested in the private lab build.

### Rate handling and data-mode boundary

The next lab build treated MICA's higher downstream advertisement as a
ceiling for the long record and retained the caller's own proposed rate
for this call. Open D-Modem's datapump entered data mode at 32,000 bit/s
downstream and 31,200 bit/s upstream. An instruction trace on MICA
independently measured the same rates. It captured downstream mapper
index `0013` and a 78-bit upstream mapping frame every 2.5 ms. MICA posted
`4000` at 21.150625 s and entered error-control negotiation at 21.20 s.

The v90modem receiver found six clean priming frames and decoded 32,000
bit/s data frames from MICA's direct PCM capture. With its analogue
equalizer enabled, it also found six clean priming frames in the caller's
actual DSP-input recording after conversion to 8 kHz for replay. Both
paths selected the 32,000 bit/s table from the priming frames. The live
Open D-Modem call did not reach error-corrected `CONNECT` or pass the
payload check. MICA reported `STEADY` at 31.35 s and retrained at 32.65 s.
The remaining live qualification is the caller's data-frame acquisition
and error-control exchange using the K56flex data stream.
