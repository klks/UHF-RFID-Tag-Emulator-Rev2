#!/bin/bash
# build.sh <app> [flash] [rev1|rev2]     app = diag | tag | boot     -> build/<app>.elf / .hex
# Bare-metal CMSIS build (no HAL). Uses the CubeIDE-generated startup file.
# rev1 / rev2 = carrier board (app/board.h, BOARD_REV); default rev2, the board in use since 2026-11-20.
#
# Flash layout (app/fwimg.h): bootloader pages 0-3, tag firmware pages 4-61, tag image 62-63.
#   tag   links at 0x08002000 (tag_app.ld); tools/fwimage.py patches its size + CRC record, giving
#         build/tag.bin (for tools/fwupdate.py over USB) and build/tag.hex (SWD). Also builds the
#         bootloader; "flash" programs both over SWD.
#   boot  the bootloader alone (boot/boot.c, boot/boot.ld), board-independent.
#   diag  a standalone image at 0x08000000 (STM32G431CBTX_FLASH.ld): it overwrites the bootloader;
#         "build.sh tag flash" puts both back.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
# Tools (see AGENTS.md), from the environment:
#   ARM_GCC_PREFIX  Arm GNU toolchain prefix (default arm-none-eabi, i.e. on PATH), e.g.
#                   /opt/arm-gnu-toolchain-14.2.rel1/bin/arm-none-eabi
#   CMSIS_DIR       Drivers/CMSIS of the STM32CubeG4 package (built with STM32Cube_FW_G4_V1.6.3)
#   JLINK           SEGGER J-Link Commander, for "flash" (default JLink; JLinkExe on Linux / macOS)
#   PYTHON          Python 3 with pyserial (default python)
GCC="${ARM_GCC_PREFIX:-arm-none-eabi}"
CMSIS="${CMSIS_DIR:?set CMSIS_DIR to Drivers/CMSIS of the STM32CubeG4 package, see AGENTS.md}"
JLINK="${JLINK:-JLink}"
PYTHON="${PYTHON:-python}"
APP="${1:-diag}"
REV=2
for a in "$@"; do
  case "$a" in
    rev1) REV=1 ;;
    rev2) REV=2 ;;
    rev*) echo "unknown board $a (rev1 or rev2)"; exit 1 ;;
  esac
done
OUT="$HERE/build"
mkdir -p "$OUT"
CPU="-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard"
INC="-I$HERE/app -I$CMSIS/Include -I$CMSIS/Device/ST/STM32G4xx/Include"

build_boot(){
  "$GCC-gcc" $CPU -Os -g -Wall -Wextra -ffreestanding -ffunction-sections -fdata-sections -DSTM32G431xx $INC $BOOT_CFLAGS \
    -nostdlib -nostartfiles -T"$HERE/boot/boot.ld" -Wl,--gc-sections -Wl,-Map="$OUT/boot.map" \
    "$HERE/boot/boot.c" -lgcc -o "$OUT/boot.elf"
  "$GCC-objcopy" -O ihex "$OUT/boot.elf" "$OUT/boot.hex"
  "$GCC-size" "$OUT/boot.elf"
}

if [ "$APP" = "boot" ]; then
  build_boot
  HEXES="boot.hex"
else
  echo "board: rev$REV"
  SRCS="$HERE/app/$APP.c $HERE/app/board.c $CMSIS/Device/ST/STM32G4xx/Source/Templates/system_stm32g4xx.c $HERE/Startup/startup_stm32g431cbtx.s"
  LD="$HERE/STM32G431CBTX_FLASH.ld"; EXTRA=""
  if [ "$APP" = "tag" ]; then
    SRCS="$SRCS $HERE/app/usb.c $HERE/app/gen2.c"
    LD="$HERE/tag_app.ld"
    EXTRA="-DUSER_VECT_TAB_ADDRESS -DVECT_TAB_OFFSET=0x2000U -DFW_VERSION=$(date +%s)u $FW_CFLAGS"   # FW_CFLAGS: test builds
  fi
  "$GCC-gcc" $CPU -O2 -g -Wall -Wextra \
    -ffunction-sections -fdata-sections -DSTM32G431xx -DBOARD_REV=$REV $EXTRA \
    $INC \
    -T"$LD" -Wl,--gc-sections -Wl,-Map="$OUT/$APP.map" \
    --specs=nano.specs --specs=nosys.specs \
    $SRCS -o "$OUT/$APP.elf"
  "$GCC-size" "$OUT/$APP.elf"
  if [ "$APP" = "tag" ]; then
    "$GCC-objcopy" -O binary "$OUT/tag.elf" "$OUT/tag_raw.bin"
    "$PYTHON" "$HERE/tools/fwimage.py" "$OUT/tag_raw.bin" "$OUT/tag.bin" "$OUT/tag.hex"
    build_boot
    HEXES="boot.hex tag.hex"
  else
    "$GCC-objcopy" -O ihex "$OUT/$APP.elf" "$OUT/$APP.hex"
    HEXES="$APP.hex"
  fi
fi
if [ "$2" = "flash" ]; then
  cd "$OUT"
  { printf 'connect\nr\n'; for h in $HEXES; do printf 'loadfile %s\n' "$h"; done; printf 'r\ng\nexit\n'; } > flash.jlink
  "$JLINK" -device STM32G431CB -if SWD -speed 4000 -autoconnect 1 -NoGui 1 -CommanderScript flash.jlink 2>&1 \
    | grep -E "Flash download|Error|FAILED|Cannot|Comparing|Erasing|Programming|Verifying|Skipped|O\.K\." | grep -v "^Comparing\|^Erasing\|^Programming\|^Verifying" | head -12
fi
