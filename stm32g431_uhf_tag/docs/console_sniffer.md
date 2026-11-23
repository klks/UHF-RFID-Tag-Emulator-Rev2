# Tag console: Gen2 sniffer (experimental, firmware from 2026-11-23)

The tag board can listen to a reader talking to a **real Gen2 tag** placed on or near its antenna and record the
real tag's replies. The emulator itself stays silent. Decoding is done on the PC for now (`tools/sniff_decode.py`).
This file is for `tools/tag_gui.py`, a phone app (not part of this release) and anyone
driving the tag by hand. Reference code: `app/tag.c` (section "Gen2 sniffer": `sniff_cmd()`, `sniff_capture()`,
`sniff_dump()`, `sniff_console()`), `tools/sniff_decode.py`.

## How it works
- `M gen2 sniff` puts the Gen2 receiver in listen-only mode: reader commands are decoded as usual, but the emulator
  never transmits (no RN16, no EPC, no access replies). `M gen2` returns to normal emulation. The sniff flag is
  **not** saved: a reset or power cycle comes back as a normal Gen2 tag. The dump's `BOARD` line shows `sniff=1`
  while it is on.
- After each Query / QueryRep / QueryAdjust (reply: RN16), ACK (reply: PC + EPC + CRC-16) and Req_RN / Access / Read
  (reply: handle / data), the detector is recorded for T1(max) plus that reply's length on the link the last Query
  set up (BLF from TRcal and DR, FM0 or Miller-M, pilot or not). Reader edges arriving meanwhile are queued and
  replayed, so no reader command is lost.
- Only one capture is held. An RN16 capture is kept only if the reader ACKs right after it (otherwise it was an
  empty slot) - so with Q > 0 the slot the real tag answers in is the one kept.
- Visibility depends on the board's diode detector: on some hop channels a real tag's reply arrives at a phase that
  barely changes the envelope and is not seen at all (about half with the ES-F3105U, nearly none with the YRM100).
  A reply that is seen decodes reliably; an RN16 has no CRC, so a rare bit error there is not detected.

## READER lines: what the reader did to the real tag (event lines, `@<ms> READER ...`)
In sniff mode the board logs the access commands a reader sends to the real tag, decoded. **Only verified values
are shown:** the reader's frame passed its CRC-16, and any value the reader sends cover-coded (Access / Kill password
halves, Write data, XORed with an RN16 the tag sent) is shown only when the board decoded the real tag's reply to the
Req_RN before it, with a good CRC-16. Otherwise the line is dropped and counted (`S i` `dropped=`).
```
@9633 READER READ bank=tid ptr=0 cnt=6 data=E280110C200012345678ABCD    (data = the tag's reply, decoded and CRC-checked)
@9700 READER READ bank=user ptr=0 cnt=2 -> tag error 04                 (the tag answered with an error code)
@9710 READER READ bank=user ptr=0 cnt=2                                 (the tag's reply was not seen)
@9884 READER ACCESS password 12345678 handle=8E48                       (both halves, uncovered)
@9900 READER KILL password 87654321 handle=8E48
@9910 READER WRITE bank=user ptr=0 data=ABCD
@9920 READER BLOCKWRITE bank=user ptr=0 cnt=2 data=12345678
@9930 READER BLOCKERASE bank=user ptr=0 cnt=4
@9940 READER LOCK epc=lock user=permalock (mask=00F3 action=00F2)
```
- Banks: `reserved`, `epc`, `tid`, `user`; `ptr` / `cnt` in words. A password line appears after the second half.
- A READ line is shown even when the tag's reply was not seen (the command itself decoded), just without data.
- These lines never start with the emulator's own words (`WRITE bank=`, `ACCESS ok`, ...), so a tool that tracks the
  emulated tag's memory from its event lines is not misled.
- Also in sniff mode: Select lines as usual; unknown frames only when their CRC-16 checks (vendor commands);
  no BADCRC, CRC-5, EDGE LOST or NOREPLY lines (failures are dropped). Inventory commands (Query, ACK, ...) are not
  logged - the captures cover those.
- `S i` adds `replies_ok=` / `replies_failed=` (tag replies decoded on the board), `dropped=` and `acc_c1..c8=`
  (access commands seen: Req_RN / Read / Write / Kill / Lock / Access / BlockWrite / BlockErase).

Bench, 2026-11-23, FM-5XX reading a real card (TID, EPC, and a read with access password 12345678): every read the
reader completed was logged with the same data, both Access attempts logged with the password, nothing dropped.

## Commands (one per line)
| Line | Effect |
|---|---|
| `M gen2 sniff` | Gen2, listen only (answered `OK M gen2 sniff`). |
| `M gen2` | Normal Gen2 emulation again. `M 6b` also turns sniffing off. |
| `S a N [q\|Q\|a\|r]` | Dump the next N (1-50) captures as they happen, of one kind: `q` RN16 (only slots the reader ACKed), `Q` RN16 including empty slots, `a` EPC (after ACK), `r` access replies; no letter = any kind. `S a 0` stops. Answered `OK S a ...`, then a `SNIFFCAP` block per capture. |
| `S d` | Dump the last capture now (`SNIFFCAP none` if there is none). |
| `S e BITS` | Reply length assumed after an ACK, 16-528 bits (default 128 = PC + 96-bit EPC + CRC). Raise it for longer EPCs. |
| `S i` | Counters: `SNIFF on= link= m= trext= blf_hz= caps= dumps= queued_edges= lost_edges= empty_slots= late_skipped= ended_early= epc_bits= pending=` (key=value; new keys may be added). |

Captures are dumped from the main loop when the air has been quiet ~0.6 ms, and an RN16 capture waits up to 5 ms for
the reader's ACK, so a dump never interrupts an exchange. A capture is skipped while one is waiting to be dumped.

## `SNIFFCAP` block
```
SNIFFCAP kind=rn16 cmd=1 n=1382 dec=1 ns=447 ref=1208 idle=580 late_ns=7500 real_ns=451 scale=2 m=0 trext=1 tpri_ns=12294 bits=16 ms=5980 ack_rn16=9237 acks=1
8A8B8C... (hex, 64 bytes per line)
SNIFFCAP_END
```
Header (key=value, parse by name, ignore unknown keys):
- `kind` `rn16` / `epc` / `access`; `cmd` the reader command that triggered it (gen2 command type, or the access
  opcode such as 194 = 0xC2 Read); `bits` the reply length the window was sized for.
- `n` samples; `dec` ADC samples averaged per stored sample; `ns` ns per stored sample; `real_ns` measured ns per ADC
  sample (~447-451: the loop kept up).
- Sample format: `scale=2` = one byte per sample, `(adc - ref) / 2 + 128` (so +-256 ADC counts around the carrier
  level `ref`, taken at the start of T1); `fmt=bits` = a 1-bit slice, 8 samples per byte MSB first (1 = above a
  centred moving average over two subcarrier cycles), used when bytes would give fewer than 4 samples per
  subcarrier half-period (long Miller replies). A 1-bit capture holds up to 16000 samples (7.1 ms).
- Link: `m` 0 = FM0, 2/4/8 = Miller-M; `trext` pilot; `tpri_ns` 1/BLF.
- `ack_rn16` the RN16 the reader echoed in its last ACK, `acks` ACKs seen - for an RN16 capture this is the value to
  compare the decode with. `late_ns` how late after the command's last edge the capture began. `ms` board time.

## Decoding
`python tools/sniff_decode.py CAP.txt ...` (one SNIFFCAP block per file) prints e.g.
```
CAP.txt: RN16 9237 (reply from 100 us)  reader ACKed 9237
CAP.txt: PC 3400 EPC E20034120000000000001234 CRC ok (128 of 128 bits decoded)
CAP.txt: rn16 - no FM0 preamble found (85 edges)
```
`sniff_decode.decode_text(text)` does the same for a block held in memory (tag_gui uses it). FM0 and Miller-2/4/8,
pilot or not. Limits: an EPC reply longer than 7.1 ms (Miller-8 below ~160 kHz BLF, Miller-4 at 80 kHz) does not
fit the buffer.

Bench results, 2026-11-23, real card between our antenna and the reader, each reader at its own settings:
YRM100 (FM0 80 kHz) ~100 % RN16 / EPC; FM-5XX (FM0 40 kHz) 15 of 16 visible RN16 right, 9 of 10 EPC CRC ok;
ES-F3105U (Miller-4 200 kHz) about half visible, all visible ones right.
