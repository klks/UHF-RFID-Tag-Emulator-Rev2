/* fwimg.h - flash layout and firmware-update records, shared by the bootloader (boot/boot.c),
 * the tag firmware (app/tag.c) and the host tools (tools/fwimage.py, tools/fwupdate.py).
 *
 * MCU flash (STM32G431CB, 128 KB, 64 pages of 2 KB, single bank):
 *   pages  0-3   0x08000000   8 KB   bootloader (never written by an update)
 *   pages  4-59  0x08002000 112 KB   firmware; a fw_info_t record at FW_APP_BASE + FW_INFO_OFF
 *   pages 60-61  0x0801E000   4 KB   ISO 18000-6B memory, locks and protocol mode (tag.c, "6B store";
 *                                    116 KB of firmware until 2026-11-23)
 *   pages 62-63  0x0801F000   4 KB   tag memory image and settings (tag.c, "non-volatile tag image")
 *
 * SPI flash (rev2: W25Q64JV 8 MB / W25Q128JV 16 MB; none on rev1):
 *   0x000000  128 KB  slot NEW:  an image received over USB (U b / U w / U e)
 *   0x020000  128 KB  slot PREV: the firmware that ran before the last install (rollback)
 *   0x040000  ...     event log ring (tag.c), to the end of the chip
 *   Each slot: a fw_slot_t header in its first 256-byte page, the image from +FW_SLOT_DATA.
 *
 * Update: the firmware receives an image into NEW, checks it, marks it PEND and resets. The
 * bootloader copies the running firmware to PREV, marks NEW INST, copies NEW into MCU flash,
 * checks it, marks it TRIAL and starts it under the watchdog (~32 s). The firmware marks it OK
 * once it has run for FW_CONFIRM_MS. A TRIAL image that is reset FW_TRIES times without
 * confirming is replaced by PREV (rollback) and marked FAIL.
 * States only ever clear bits (NOR flash programs 1 -> 0 without an erase), so a power cut at
 * any point leaves either the old or the new state, never a torn one.
 *
 * CRC: CRC-32 as zlib.crc32 / Ethernet (poly 04C11DB7 reflected, init and final xor FFFFFFFF),
 * over the image's `size` bytes with fw_info_t.crc read as 0. The G4's CRC unit computes it with
 * 32-bit writes, CR = REV_IN by word + REV_OUT, INIT = FFFFFFFF, result xor FFFFFFFF. */
#ifndef FWIMG_H
#define FWIMG_H
#include <stdint.h>

#define FW_BOOT_BASE   0x08000000u
#define FW_BOOT_SIZE   0x2000u
#define FW_APP_BASE    0x08002000u
#define FW_APP_MAX     (112u * 1024u)          /* up to 0x0801DFFF: pages 60-63 are never touched */
#define FW_B6NV_PAGE0  60u                     /* 6B store: pages 60-61 */
#define FW_INFO_OFF    0x200u                  /* fw_info_t, after the 0x1D8-byte vector table */
#define FW_PAGE        2048u

#define FW_INFO_MAGIC  0x49574655u             /* "UFWI" */
typedef struct {
    uint32_t magic;       /* FW_INFO_MAGIC */
    uint32_t size;        /* bytes from FW_APP_BASE, a multiple of 8 (patched by fwimage.py) */
    uint32_t crc;         /* see above (patched by fwimage.py) */
    uint32_t version;     /* build time, seconds since 1970 */
    uint32_t board;       /* BOARD_REV the image was built for */
    uint32_t spare[3];
} fw_info_t;
#define FW_INFO_CRC_OFF (FW_INFO_OFF + 8u)     /* byte offset of fw_info_t.crc in the image */

#define FW_SLOT_NEW    0x000000u
#define FW_SLOT_PREV   0x020000u
#define FW_SLOT_SIZE   0x020000u
#define FW_SLOT_DATA   256u
#define FW_LOG_BASE    0x040000u

#define FW_SLOT_MAGIC  0x544C5355u             /* "USLT" */
typedef struct {
    uint32_t magic;       /* FW_SLOT_MAGIC */
    uint32_t size, crc, version, board;        /* the image's fw_info_t values */
    uint32_t hcrc;        /* CRC-32 of the five words above */
    uint32_t state;       /* FW_ST_* */
    uint32_t tries;       /* trial boots used: one more bit cleared per trial boot */
} fw_slot_t;
#define FW_ST_RECV     0xFFFFFFFFu   /* being written, not usable */
#define FW_ST_PEND     0xFFFFFFF0u   /* complete and checked: install at the next reset */
#define FW_ST_INST     0xFFFFFF00u   /* PREV holds the old firmware; copying into MCU flash */
#define FW_ST_TRIAL    0xFFFFF000u   /* installed, running on trial */
#define FW_ST_OK       0xFFFF0000u   /* confirmed by the firmware (PREV: a complete backup) */
#define FW_ST_FAIL     0x00000000u   /* refused, or rolled back */
#define FW_TRIES       3u
#define FW_CONFIRM_MS  3000u

/* Requests to the bootloader across a reset: TAMP->BKP0R (kept through a system reset while the
 * chip stays powered; written with PWR->CR1 DBP set). Cleared by the bootloader. */
#define FW_REQ_ROM     0x21554644u   /* "DFU!": start the ST system bootloader (USB DFU) */
#define FW_REQ_PREV    0x56455250u   /* "PREV": restore the PREV slot */
#define FW_ROM_BASE    0x1FFF0000u   /* STM32G4 system memory (AN2606) */
#endif
