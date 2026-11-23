# Tag console: ISO 18000-6B additions (firmware from 2026-11-23)

The tag emulator speaks one protocol at a time: **EPC Gen2** (as before) or **ISO 18000-6B** (modelled on the NXP
UCODE HSL, data sheet SL3ICS3001). This file lists what the console gained for it, for `tools/tag_gui.py`, the
a phone app (not part of this release) and anyone driving the tag by hand. Reference code:
`app/tag.c` (`b6_console()`, `b6_cmd()`, section "ISO 18000-6B"), `tools/tag_gui.py` (`B6State`, `b6_apply_lines`,
`_tab_6b`).

## Which protocol is active
- The dump's `BOARD` line ends with `proto=gen2` or `proto=6b` (key=value, like the rest of that line).
- A board in 6B mode does not answer Gen2 readers at all (and the other way round): a tool that expects Gen2 should
  check `proto=` and say so instead of reporting "no tag".
- The mode is kept in flash (survives resets and power cycles). `r` (Gen2 factory reset) does **not** change it.
- **The board's button** (core board K1 / rev3 SW3 USER, PA0) toggles the mode; the **LED** (PC13) is off in Gen2,
  on in 6B, and blinks inverted for 50 ms on every reply. A button press logs `@<ms> MODE 6b (button)`, so a tool
  should refresh (`d`) when it sees a `MODE` line.

## Commands (one per line, answered by `OK <line>` / `ERR <line>` unless noted)
| Line | Effect |
|---|---|
| `M gen2` / `M 6b` | Switch protocol (saved). `M 6b listen` = 6B, decode and log only, never answer (sniffing). |
| `B d` | 6B dump (below). Ends with `B6 END` (no `OK` line). |
| `B w AA HH..` | Write bytes from address AA (hex) into the 6B memory, ignoring locks. At most 32 bytes per line (UART lines are 95 characters). |
| `B l AA 0` / `B l AA 1` | Clear / set the lock bit of byte AA (on the emulator a lock can be undone; on a real tag Lock is permanent). |
| `B r` | 6B factory image: UID E0 04 13 37 CA FE BA BE, bytes 8-10 00, 11 02, 12-17 FF, 18-DB 00, DC-DF "W_OK"; bytes 0-7 locked, the rest open. |
| `B t` | 6B self-test. Two result lines: `6B RECEIVER PASS n passed, m failed` (or FAIL), then `6B COMMANDS PASS ...` (or FAIL) - wait for the second. Takes about 1-2 s. |
| `B p MS` | 6B power-loss time (carrier off longer than this resets the 6B state; default 50). |
| `B s N`, `B o N`, `B q US`, `B c`, `B c d` | Bring-up knobs (quiet length, modulation options, extra delay, reply capture). Not for normal use. |

`B w`, `B l`, `B r` and `M` mark the 6B store dirty; the tag saves it to flash ~0.1 s after the reader's carrier goes
(log line `@<ms> 6B store saved (page 60|61 slot n)`), like the Gen2 image.

## `B d` output
```
B6MEM 0000 E0 04 13 37 CA FE BA BE 00 00 00 02 FF FF FF FF FF FF 00 00 00 00 00 00 00 00 00 00 00 00 00 00
B6MEM 0020 ...                       (7 lines, 32 bytes each, address in hex: 0000 0020 ... 00C0)
B6LOCK FF 00 00 ... (28 bytes)       lock bits, MSB first: byte A is locked if bit (0x80 >> (A & 7)) of byte A>>3 is set
B6STATE state=0 count=0 desb=0 write_ok=0 lockable=none frames=0 badcrc=0 coding=0 unknown=0 tx=0 lag_us=0 listen=0 por_ms=50 unsaved=0 saves=0
B6 END
```
`B6STATE`: `state` 0 READY / 1 ID / 2 DATA_EXCHANGE; `count` the collision-arbitration counter; `desb`, `write_ok`
the two flags; `lockable` the byte a LOCK would be accepted for (or `none`); `frames` / `badcrc` / `coding` /
`unknown` reader frames decoded, with a CRC error, with a Manchester error, with an unknown command code; `tx`
replies sent; `listen` 1 in `M 6b listen`; `unsaved` 1 while the 6B store has a change not yet in flash; `saves`.
New keys may be added: parse key=value, ignore unknown ones.

## Event lines (`@<ms> ...`, like the Gen2 ones)
- `MODE 6b (console|button)` / `MODE gen2 (...)` - protocol switched.
- `6B RX <COMMAND> STDEL<1|2> crc ok: <bytes> (half-bit <ns> ns)` - a reader command (detail level `v 1` and up);
  `BAD CRC` instead of `crc ok` at any level.
- `6B TX <bytes incl. CRC> state=<n> count=<n> late_ns=<n>` - our reply (`v 1`).
- `6B NOREPLY <reason> state=<n> write_ok=<n> por=<n>` - a command naming this tag that got no reply, e.g.
  `READ_VERIFY_4BYTE with WRITE_OK clear` (`v 1`).
- `6B RX unknown command code 00xx`, `6B store saved ...`, `6B store save interrupted by a reader - will retry`,
  `6B store save FAILED`.

## Image files (tag_gui "Save image" / "Load image", JSON)
An image saved by tag_gui from 2026-11-23 has an extra key:
```json
"iso6b": {"mem": "<448 hex digits: the 224 bytes>", "locked": [0, 1, 2, 3, 4, 5, 6, 7]}
```
Loading writes it back with `B w` (32 bytes per line) and `B l` for every byte whose lock differs (tag_gui
`b6_apply_lines`). Images without the key leave the tag's 6B image alone. The protocol mode is not part of the image.

## Readers
Bench-tested with the LJYZN-105 (RRU9809 family, host commands 0x50-0x55): the author's reader regression suite (not published), 6B section 21/21 -
inventory, conditional inventory (all four comparisons), read, write (whole and partial 4-byte blocks), check lock,
lock byte, writes to locked bytes refused. About 70 % of single 6B inventories find the tag at a good spot, as for a
real card.
