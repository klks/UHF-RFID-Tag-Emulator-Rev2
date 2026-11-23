# UHF RFID Tag Emulator (rev2)

A programmable **EPC Gen2 (ISO 18000-63) UHF RFID tag** built from an STM32G431 and a small RF front
end: a sacrificial tag for testing UHF readers, so experiments with Lock, Kill, passwords and odd
commands never brick a real tag. It also emulates **ISO 18000-6B**, and it can **sniff** a real tag's
replies to a reader.

It works by backscatter, like a real passive tag: it decodes the reader's commands with a diode
detector and answers by switching the antenna load. It does not transmit a carrier of its own.

![rev2 board, top](uhf_tag_rev2/uhf_tag_rev2_render_top.png)

## What it does

- **EPC Gen2 tag:** inventory (Query / QueryRep / QueryAdjust, slots, ACK), Select (SL and the
  inventoried flags), Req_RN, Read, Write, BlockWrite / BlockErase, Access, Lock / permalock, Kill,
  FM0 and Miller-2/4/8 with or without pilot, flag persistence per the standard.
- **Vendor commands:** NXP ReadProtect / ResetReadProtect / ChangeEAS / ChangeConfig / EAS_Alarm and
  Impinj Monza QT, emulated as state.
- **Memory:** up to a 496-bit EPC, 512-bit TID and 512-bit User memory, longer Reserved banks, kept
  in MCU flash (survives power cycles and firmware updates).
- **Logging:** a timestamped log of every command a reader sends, including the passwords it tries,
  on the console and (rev2) in the SPI flash.
- **Fault injection:** silent, bad CRC, error code, late, wrong data, "no store", per reply kind, with
  a count and a percentage.
- **ISO 18000-6B** (modelled on the NXP UCODE HSL): all its commands, 224 bytes with per-byte locks.
  Switch protocols from the console or with the board button; the LED shows the mode.
- **Gen2 sniffer (experimental):** with a real tag near the antenna, the board stays silent, records
  the real tag's replies and decodes them (FM0 and Miller). In sniff mode it also logs what the reader
  did to the real tag (`READER READ ... data=...`, `READER ACCESS password ...`, writes, locks),
  showing only values it could verify by CRC.
- **Firmware update over USB:** an 8 KB bootloader, staging in the SPI flash, trial boot under the
  watchdog with automatic rollback, and ST USB DFU as a last resort.
- **Self-tests on the board:** `t` (247 Gen2 checks) and `B t` (6B receiver and commands).
- **Host tools:** a Tk control panel (`tag_gui.py`), firmware update, flash-log download, a sniffer
  capture decoder.

## Control panel

![tag_gui.py, the Tag contents tab with a reader inventorying the tag](stm32g431_uhf_tag/docs/images/tag_gui.png)

`stm32g431_uhf_tag/tools/tag_gui.py` (Python 3, Tk, pyserial) finds the board's USB console by its
USB ID and shows what the tag holds, which is what the reader under test has done to it:

- **Tag contents:** EPC (any length up to 31 words, with the PC word decoded), kill and access
  passwords, extra Reserved words, TID with the chip identified from GS1's MDID list (or chosen from
  it), User memory and its size, presets, the lock state of each field, Killed, and the NXP / Impinj
  vendor state.
- **Behaviour:** flag persistence (S1 / S2 / S3 / SL times), security timeout after a wrong password,
  carrier floor (receiver sensitivity), and workarounds for reader quirks.
- **Fault injection:** arm a fault per reply kind: silent, bad CRC, error code, late, wrong data,
  accept but do not store; for a number of replies or a percentage of them.
- **ISO 18000-6B:** the 224-byte memory and its per-byte locks, factory image, 6B self-test.
- **Sniffer:** capture a real tag's replies (RN16, EPC, access replies), decoded as they arrive and
  checked against the reader's ACK or the CRC, and the `READER` lines (reads with their data, writes,
  passwords, locks); raw captures can be saved for `tools/sniff_decode.py`.
- **Buttons:** read / write the tag, un-kill, unlock all, factory reset, save to flash, edge trace (the
  raw intervals of the reader's frames, decoded), self-test, statistics, save / load the whole tag as
  a JSON image.
- **Tag log:** every command the reader sends, timestamped, with three detail levels; passwords the
  reader tries are highlighted; the board's flash log can be downloaded.

`python tag_gui.py --selftest` drives the same paths without clicking (round-trips values through
the board and restores them).

## How it works

- **Receive:** the reader's carrier enters at the SMA, is rectified by a forward-biased BAT54S voltage
  doubler and amplified (x11, TLV9061) into PA1. There the ADC measures the carrier level (the
  receiver calibrates on it) and comparator COMP1 turns the reader's amplitude dips into edges that
  TIM2 timestamps. The firmware decodes Gen2 PIE (or 6B Manchester) from those intervals, learns the
  link from the Query (Tari, RTcal, TRcal, DR, M, TRext) and checks every frame's CRC.
- **Reply:** replies are encoded ahead of time where possible (FM0 or Miller levels at 2 x BLF) and
  streamed by TIM1 + DMA to PA8, which drives an AS179 switch between "short" and "open" on the RF
  node: the change in reflection is what the reader decodes. A reply starts on time within T1 (tens of
  microseconds after the command).
- **Sniff:** the emulator stays silent; after each command the ADC records the detector for the time
  the real tag's reply needs, at full rate, then the firmware or the PC decodes it.
- The two pages `uhf_tag_rev2/uhf_tag_rev2_block_diagram.html` (with component values) and
  `uhf_tag_rev2_overview.html` (plain language) draw the signal paths; open them in a browser.

## Tested with

Bench-tested on the rev2 board, the tag on or near the reader antenna, each reader at its own
settings: ES-F3105U (FM0 and Miller-4, up to 200 kHz), YRM100 (MagicRF M100, FM0), FM-5XX
(FM0, 40 kHz), CPH-F206, and the LJYZN-105 for ISO 18000-6B. A full regression with all five passed
on the firmware just before the sniffer was added (Gen2 inventory, reads, writes, locks, kill,
passwords, 6B); the later changes in this snapshot (sniffer, code size reduction, console input
checks) were verified with the on-board self-tests and with the FM-5XX.

## Repository layout

| Folder | What |
|---|---|
| [`stm32g431_uhf_tag/`](stm32g431_uhf_tag/) | Firmware (bare-metal CMSIS, no HAL), bootloader, host tools, console documentation |
| [`uhf_tag_rev2/`](uhf_tag_rev2/) | The rev2 carrier board (KiCad 10): SMA input, biased BAT54S detector, video amplifier with AGC, AS179 backscatter switch, sockets for a DevEBox STM32G431C core board, SPI flash |
| [`uhf_pcb_antenna/`](uhf_pcb_antenna/) | A printed 902-928 MHz bent dipole with balun and SMA, for the tag board |

Inside the firmware folder:

| Path | What |
|---|---|
| `app/tag.c` | The tag: receiver, Gen2 / 6B state machines, replies, console, logging, sniffer, update |
| `app/gen2.c`, `gen2.h` | Gen2 command parsing and FM0 / Miller encoding |
| `app/board.c`, `board.h`, `usb.c` | Clocks, comparator / ADC / timers, USB CDC console |
| `app/fwimg.h` | Flash layout and update records, shared by firmware, bootloader and tools |
| `boot/` | The bootloader |
| `tools/` | `tag_gui.py`, `fwupdate.py`, `fwimage.py`, `flashlog.py`, `sniff_decode.py`, `tagport.py`, `tagser.py` (console over SWD), `ht008.py` (signal generator, used to tune the detector) |
| `docs/` | Console additions for ISO 18000-6B and the sniffer |

Each hardware folder is generated by the scripts in its `gen/` folder from one design table
(`gen/design.py` for the board, `gen/params.py` for the antenna); `calc/` holds the first-order
models behind the values.

## Hardware

<table>
  <tr>
    <th colspan="2">Tag board, rev2 (42.5 x 109.5 mm)</th>
  </tr>
  <tr>
    <td align="center"><img src="uhf_tag_rev2/uhf_tag_rev2_render_top.png" width="400" alt="rev2 tag board, top"><br>Top: SMA, RF front end, sockets for the core board</td>
    <td align="center"><img src="uhf_tag_rev2/uhf_tag_rev2_render_bottom.png" width="400" alt="rev2 tag board, bottom"><br>Bottom: pin labels, logo</td>
  </tr>
  <tr>
    <th colspan="2">Printed antenna, 902-928 MHz (100 x 64.5 mm)</th>
  </tr>
  <tr>
    <td align="center"><img src="uhf_pcb_antenna/uhf_pcb_antenna_render_top.png" width="400" alt="antenna, top"><br>Top: bent dipole, quarter-wave balun, pi-match pads, trim marks</td>
    <td align="center"><img src="uhf_pcb_antenna/uhf_pcb_antenna_render_bottom.png" width="400" alt="antenna, bottom"><br>Bottom</td>
  </tr>
</table>

Schematics and layouts as PDF: [tag board schematic](uhf_tag_rev2/uhf_tag_rev2_schematic.pdf),
[tag board layout](uhf_tag_rev2/uhf_tag_rev2_pcb.pdf),
[antenna schematic](uhf_pcb_antenna/uhf_pcb_antenna_schematic.pdf),
[antenna layout](uhf_pcb_antenna/uhf_pcb_antenna_pcb.pdf).

- **Carrier board (rev2):** 2 layers, 1.6 mm FR-4. Gerbers can be made from the KiCad project. BOM:
  `uhf_tag_rev2/uhf_tag_rev2_bom.csv`. Schematic and layout PDFs are in the folder.
- **MCU:** a DevEBox STM32G431C core board (STM32G431CB) on two 1x20 sockets (USB console, button
  on PA0, LED on PC13, SWD header).
- **Antenna:** any 50 ohm UHF antenna on the SMA, for example `uhf_pcb_antenna/`.
- **Programming:** a SEGGER J-Link (SWD) for the first flash; after that, firmware updates go over USB.

## Quick start

See [AGENTS.md](AGENTS.md) for the full environment setup. In short:

```bash
# build (Git Bash on Windows, or a Linux / macOS shell)
export ARM_GCC_PREFIX=/path/to/arm-gnu-toolchain-14.2.rel1/bin/arm-none-eabi
export CMSIS_DIR=/path/to/STM32Cube_FW_G4_V1.6.3/Drivers/CMSIS
bash stm32g431_uhf_tag/build.sh tag              # -> build/tag.bin, tag.hex, boot.hex

# first flash over SWD (bootloader + firmware)
export JLINK=/path/to/JLink                       # JLinkExe on Linux / macOS
bash stm32g431_uhf_tag/build.sh tag flash

# later: update over USB, then the control panel
pip install pyserial
python stm32g431_uhf_tag/tools/fwupdate.py
python stm32g431_uhf_tag/tools/tag_gui.py
```

## Console

The board has a line console on USB (CDC serial, VID:PID 0483:5740) and on its UART (115200 8N1).
One command per line, answered `OK <line>` / `ERR <line>`; `?` lists everything. It is serviced while
no reader is talking, so stop the reader for long dumps. The main commands:

| Command | What |
|---|---|
| `d` | Dump: memory banks, locks, flags, board line |
| `w B A HHHH ..` | Write words into bank B (0 Reserved, 1 EPC, 2 TID, 3 User) from word A, ignoring locks |
| `l DDDDD` | Lock state of kill / access / EPC / TID / User (0 open, 1 permanently open, 2 locked, 3 permalocked) |
| `k 0/1` | Killed flag (0 = un-kill) |
| `r` | Factory reset of the tag image |
| `z T U [R [E]]` | Bank sizes: TID and User words, Reserved words, EPC memory after the PC |
| `x KIND ACTION [param count pct]`, `x clear` | Fault injection |
| `v 0-2` | Log detail: access and security only / + our replies / + every command heard |
| `t`, `B t` | Self-tests (Gen2; ISO 18000-6B) |
| `s` | Statistics (frames, replies, timing: `late=`, `overcapture=`, `fdmax_us=`) |
| `save` | Save the tag image to flash now (otherwise it saves when the air is quiet) |
| `M gen2`, `M 6b`, `M gen2 sniff` | Protocol: Gen2, ISO 18000-6B, Gen2 sniffer |
| `B d / w / l / r` | 6B memory dump, write, lock bits, factory image |
| `S a N [q / a / r]`, `S d`, `S i` | Sniffer: dump the next N captures, the last one, counters |
| `L`, `L a`, `L c` | SPI flash log: last 64 KB, everything, clear |
| `U i / p / d` | Firmware: slot info, roll back, ST USB DFU |

Details: the comment above `console_line()` in `app/tag.c`,
[`docs/console_iso6b.md`](stm32g431_uhf_tag/docs/console_iso6b.md) and
[`docs/console_sniffer.md`](stm32g431_uhf_tag/docs/console_sniffer.md).

## Memory and firmware updates

- **MCU flash (128 KB):** bootloader in pages 0-3 (8 KB), firmware in 4-59 (112 KB, about 85 KB
  used), the 6B memory in 60-61, the Gen2 tag image in 62-63. The images are append-only records, so
  a power cut during a save leaves the previous image.
- **SPI flash (rev2, W25Q64 / W25Q128):** two firmware slots (NEW for an upload, PREV for the
  firmware that ran before it) and the event log ring from 256 KB.
- **Update:** `fwupdate.py` sends `build/tag.bin` over USB in about 5 s; the board checks its CRC,
  the bootloader backs up the running firmware, installs the new one and starts it under the
  watchdog. It confirms itself after 3 s; an image that does not is rolled back after 3 tries.
  `--rollback` goes back on request, `--dfu` starts ST's USB DFU bootloader.

## Status and limits

- Developed and tested on the bench in the 902-928 MHz band. The detector is a plain envelope
  detector: when sniffing, some hop channels show a real tag's reply too weakly to see (with one
  reader, about half of them).
- The sniffer is experimental; an RN16 has no CRC, so a rare bit error there goes unnoticed (EPC
  replies are CRC-checked).
- This is a test tool. Use it with readers you own or are allowed to test, and follow the radio
  regulations where you are.

## License

- Firmware, bootloader and tools: [MIT](LICENSE).
- Hardware design files (`uhf_tag_rev2/`, `uhf_pcb_antenna/`): CERN Open Hardware Licence v2 -
  Permissive (CERN-OHL-P-2.0), see [LICENSE-HARDWARE.md](LICENSE-HARDWARE.md).
- `stm32g431_uhf_tag/Startup/` and the CMSIS / STM32Cube headers it builds against are ST's, under
  their own licenses.
- `stm32g431_uhf_tag/tools/mdid_list.json` is GS1's public EPC MDID list (chip makers' IDs).
