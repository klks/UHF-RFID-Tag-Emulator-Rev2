/* tag.c - EPC Gen2 tag emulator for the STM32G431 + AS179 backscatter front end.
 *
 * RX: PA1 (raw detector) -> COMP1 (minus = DAC3_CH1 threshold) -> TIM2 CH1 input capture
 *     (TISEL=COMP1_OUT, falling edges, 32-bit @170 MHz). Commands decoded with gen2.c.
 * TX: PA8/MOD <- TIM1_UP -> DMA1_Ch1 -> GPIOA->BSRR, levels from gen2_encode (Miller/FM0),
 *     paced at 2*BLF (derived from the measured TRcal). Fired T1 after the Query.
 *
 * STEP 3 (this build): Gen2 inventory behaviour. Query / QueryRep / QueryAdjust drive a slot
 * counter (RN16 only in slot 0), a matching ACK gets PC+EPC+CRC16, and the per-session inventoried
 * flag flips after a read so the tag stays quiet until the carrier drops or the reader targets the
 * other flag state. Every reply is framed by symbol count and fired inside T1.
 * STEP 4: Select (SL + inventoried flag presets by mask match) and the access commands Req_RN,
 * Read and Write against a small RAM memory map (Reserved / EPC / TID / User). Written data is
 * RAM-only and is lost on reset.
 * STEP 5: Access (password -> secured state), Lock (per-bank lock / permalock bits, enforced on
 * Read of the passwords and on Write) and Kill (tag stays silent until the MCU is reset).
 * STEP 6: BlockWrite / BlockErase; the whole tag image (EPC, TID, passwords, user memory, lock
 * bits, killed flag) is kept in the last flash page and survives power cycles; a line console
 * on USART1 lets a host tool read and set everything (see tools/tag_gui.py).
 * Not implemented: the optional security / file / custom commands.
 * g_force = 1 (SWD) restores the bring-up behaviour: RN16 to every Query, flags ignored.
 * Log on USART1 (COM52).
 */
#include <stddef.h>
#include "board.h"
#include "fwimg.h"
#include "gen2.h"
#include "usb.h"
/* Console, dump / stat printers and the self-tests: nothing here runs while a frame is being received
 * or answered, so it is built for size. Not for anything rx_edge(), the TX engine, the sniffer capture /
 * decode or the 6B receive / reply path calls. */
#define COLD __attribute__((optimize("Os")))
/* The log helpers are called from ~every function; inlined they filled GCC's inline budget for this one
 * translation unit (2026-11-23 review: noinline saves ~12 KB, the budget goes to the reply path instead) */
#define NOINL __attribute__((noinline))

#define CYC_US   170u
/* Memory the tag offers. The TID and User sizes can be changed from the console ("z"), up to: */
#define EPC_WORDS_MAX   31u      /* 496-bit EPC, the most a PC word can describe */
#define TID_WORDS_MAX   32u      /* 512 bits: room for a TID with extended (XTID) data */
#define USER_WORDS_MAX  32u      /* 512 bits */
#define RES_WORDS_MAX   12u      /* Reserved bank: kill + access password, then up to 8 more words (Monza 4QT has 7) */
#define READ_WORDS_MAX  33u      /* per Read command: a whole 33-word EPC bank (further limited by DYNLV) */
#define MAXSYM   330u    /* longest frame kept: BlockWrite of 16 words = 316 intervals */
/* Reply buffers, one byte per half-symbol, written directly by gen2_encode_to (no level buffer):
 *   RN16 (16+6+16+1) x 16 = 624 at Miller-8 + pilot;
 *   PC + EPC + CRC: 4416 = a 496-bit EPC at Miller-4 + pilot ((16+6+528+1) x 8 = 4408); at Miller-8
 *   EPCs up to ~220 bits fit, a longer one leaves the tag unable to answer on that link (logged);
 *   dynamic replies (Read etc.) 3072 = 20 words at Miller-4 + pilot, 8 at Miller-8, all 33 at FM0. */
#define RNLV     640u
/* Receive timing that follows the reader's link (all in timer cycles, re-learned from every
 * Query), so Tari from 6.25 to 25us works without rebuilding:
 *   g_gap_min   an interval longer than this starts a new frame. It has to sit between TRcal
 *               (the longest interval inside a frame) and the reader's tightest command
 *               spacing; 1.11 x TRcal gives 118us on the ES-F3105U default link, where
 *               repeated Selects arrive only ~130us apart.
 *               Falls back to the default after a run of undecodable frames, in case it was
 *               learned on a faster link than the one now in use.
 *   g_glitch    an interval shorter than this is comparator chatter (before RTcal is known). */
static uint32_t g_gap_min = 118u * CYC_US;
static const uint32_t g_glitch = 3u * CYC_US;
static uint8_t  g_badframes = 0;

/* MOD = PA8: high = antenna OPEN (RX / idle), low = SHORT (reflect).
 * Replies are streamed by DMA as one byte per half-symbol into the second byte of GPIOA->ODR
 * (bits 8..15; GPIO registers allow byte access). PA8 is the only output in that byte - PA9/PA10
 * are USART1 and PA13/PA14 SWD in alternate-function mode, which ODR does not drive - so the
 * byte is simply 1 for OPEN and 0 for SHORT. A quarter of the RAM of 32-bit BSRR words. */
#define BSRR_OPEN  (1u << 8)
#define LV_OPEN    0x01u
#define LV_SHORT   0x00u

/* Offset from a command's last captured edge to TIM1 start (CEN), in timer cycles.
 * That edge is the FALLING edge of the last symbol, so its low pulse PW (~Tari/2) is still to
 * come before T1 = max(RTcal, 10 x Tpri) starts counting, and the stream's first level is idle,
 * so the first visible MOD edge is about one subcarrier period (Tpri) after CEN:
 *     offset = Tari/2 + T1 - Tpri          (70us on the ES-F3105U default link, bench-verified)
 * For FM0 the first edge comes after only Tpri/2 (the reply starts reflecting), see on_query.
 * Recomputed from every Query. g_fire_us != 0 (SWD) overrides it for bench tuning. */
static uint32_t g_fire_cyc = 70u * CYC_US;
volatile uint32_t g_fire_us = 0;
static inline uint32_t fire_delay(void){ return g_fire_us ? g_fire_us * CYC_US : g_fire_cyc; }

static uint32_t g_iv[MAXSYM];
static uint8_t  g_bsrr[RNLV];
static gen2_tag_t g_tag = { .rng = 0xCAFE1234u };
/* Counters, readable over SWD. */
volatile uint32_t g_txcount = 0, g_nack = 0, g_nmatch = 0, g_nqrep = 0, g_logdrop = 0;

/* Pre-encoded next reply (built in idle time so the Query->reply path does no encoding). */
static uint8_t  g_prep_ok = 0, g_prep_m = 0, g_prep_trext = 0, g_have_link = 0;
static uint16_t g_prep_rn16 = 0, g_sent_rn16 = 0;
static uint32_t g_prep_nlev = 0;
static uint8_t  g_awaiting = 0;          /* an RN16 went out; the next ACK is the verdict */

/* The identity we present, and its pre-encoded PC+EPC+CRC reply (constant per link setting). */
static gen2_tag_cfg_t g_cfg;             /* live copy; factory values below */
static const gen2_tag_cfg_t g_cfg_default = {
    .pc = 0x3000,                                  /* 6 words -> 96-bit EPC */
    .epc = {0x00,0x00,0x00,0x00,0x0C,0x0F,0xFE,0xEB,0xAB,0xE3,0x13,0x37},  /* ...C0FFEEBABE31337 */
    .epc_len = 12,
};
#define EPCLV 4416u
static uint8_t  g_bsrr_epc[EPCLV];
static uint32_t g_epc_nlev = 0;          /* 0 = this link setting's reply does not fit EPCLV */
static uint32_t g_arr = 0;               /* 2*BLF reload from the last Query's TRcal */
volatile uint32_t g_nepc = 0;            /* EPC replies sent */

/* Memory map behind Read / Write / Select. Everything writable lives in RAM. */
static uint16_t g_reserved[RES_WORDS_MAX];   /* kill password, access password (both zero = unlocked), extra words */
static uint8_t  g_res_len = 4;           /* Reserved words the tag offers (4..RES_WORDS_MAX) */
/* EPC memory after the PC, in words, when it is longer than the EPC its PC describes (cards whose
 * PC says 6 words but hold 8 have it read back as the EPC bank's words 8-9); 0 = the bank ends with
 * the EPC. The PC, StoredCRC and the inventory reply still cover only the PC's length. */
static uint8_t  g_epc_mem = 0;
static uint16_t g_user[USER_WORDS_MAX];
static uint16_t g_tid[TID_WORDS_MAX];    /* read-only over the air, settable from the console */
static uint8_t  g_tid_len = 4, g_user_len = 8;   /* words the tag currently offers */
static const uint16_t g_tid_default[4] = { 0xE2FF, 0xF001, 0xC0FF, 0xEE42 };   /* class E2h, made-up vendor */
static uint8_t  g_nv_dirty = 0;          /* tag image differs from what is in flash */
static uint8_t  g_epc_dirty = 0;         /* EPC bank was written: PC+EPC reply needs re-encoding */

/* Replies whose content is only known when the command arrives (Req_RN, Read, Write). */
#define DYNLV 3072u
static uint8_t  g_bsrr_dyn[DYNLV];
static uint16_t g_handle = 0, g_cover = 0;   /* access handle; last RN16 issued for cover-coding */
static uint8_t  g_sl = 0;                /* SL flag (Select) */
/* Gen2 conformance details (see the comments where they are used) */
static uint8_t  g_trunc = 0;             /* last valid Select asked for truncated replies */
static uint16_t g_trunc_bit = 0;         /* EPC bit where a truncated reply starts */
static uint8_t  g_round_trunc = 0;       /* this round's ACK reply is truncated */
static uint8_t  g_t2_armed = 0;          /* replied in reply / acknowledged: T2 is running */
/* Carrier detection floor, ADC counts above the idle level: weaker carriers are not received.
 * Console "g N", kept with the image when it is not the board default. A carrier seen below it is reported as "WEAK carrier" (at most twice a
 * second) so a tag can be positioned for a weak reader (LJYZN-105: 13 dBm maximum). */
#define FLOOR_MIN 20u
#define FLOOR_MAX 3000u
volatile uint32_t g_floor = BOARD_FLOOR;
static uint32_t g_flash_id;              /* JEDEC ID of the SPI log flash read at boot, 0 = none (board.h) */
static uint32_t g_weak_max = 0, g_weak_at = 0;
volatile uint32_t g_dly_us = 500;        /* delayed replies (Write, Lock, Kill, Block*, vendor writes)
                                            start this long after T1, like a real tag that has to
                                            program its memory first; the CPH-F206 misses them at
                                            T1 and takes 0.1-1.5 ms (j N, in us; 0 = at T1) */
volatile uint32_t g_por_us = 3000;       /* carrier absent this long = power lost (c N, in us) */
volatile uint32_t g_t2_tpri = 32;        /* T2(max) in Tpri (standard: 20..32); 0 = never expire */
volatile uint32_t g_nbadcrc5 = 0, g_nimproper = 0, g_nt2 = 0;
/* Vendor (custom command) state - see on_custom() */
static uint16_t g_nxp_cfg = 0, g_qt = 0, g_qt_volatile = 0;
static uint8_t  g_nxp_psf = 0, g_nxp_rp = 0, g_qt_vol_valid = 0;
static uint32_t g_eas_hi = 0, g_eas_lo = 0;     /* NXP EAS alarm code (see on_eas_alarm) */
volatile uint32_t g_neas = 0;
volatile uint32_t g_ncustom = 0;
volatile uint32_t g_nreqrn = 0, g_nread = 0, g_nwrite = 0, g_nselect = 0, g_nbadcrc = 0;

/* Lock state per field, as (pwd-lock << 1) | permalock:
 *   0 = writable in open and secured     1 = permanently writable
 *   2 = writable only in secured         3 = never writable
 * For the two passwords the same bits also gate reading. Cleared only by an MCU reset. */
enum { LK_KILL, LK_ACCESS, LK_EPC, LK_TID, LK_USER };
static uint8_t  g_lock[5];
volatile uint8_t g_killed = 0;           /* Kill succeeded: ignore the reader until MCU reset */
static uint8_t  g_acc_step = 0, g_kill_step = 0;   /* two-step password commands: 1 = first half seen */
static uint16_t g_pw_hi = 0;
volatile uint32_t g_naccess = 0, g_nlock = 0, g_nkill = 0;

/* Reader-compatibility switch. The ES-F3105U (fw 2.3) never follows a successful Access with
 * its Lock when the handle's top bit is 1 (26 of 26 attempts split exactly on that bit), as if
 * it read the first bit of the Access reply as an error header. The standard gives that reply
 * no header, so the default stays faithful; set this to 1 to only issue handles below 0x8000. */
volatile uint8_t g_handle_msb0 = 0;
volatile uint8_t g_cmd = 0;              /* console command mailbox, writable over SWD */

/* ---------------- non-blocking log ----------------
 * A blocking uart_puts costs ~87us/char - far longer than T1 (62us) or T2 (15-100us), so
 * nothing in the RX/TX path may print. Lines go to a ring and drain one char per loop pass. */
#define LOGSZ 4096u
static char g_log[LOGSZ];
static uint32_t g_lh = 0, g_lt = 0;
static uint8_t  g_lskip = 0;
/* One output at a time: while a host has the USB virtual COM port open (g_usb_on, usb.c) the
 * ring drains to USB only, otherwise to the UART only. Both share the tail g_lt, so at a handover
 * the new port carries on where the old one stopped. The UART gets a one-line note (g_unote)
 * each time the log moves. Commands are taken from both ports either way. */
static uint8_t  g_usb_on = 0;
static const char *g_unote = 0;
volatile uint8_t g_selftest = 0;        /* self-test running: no transmit, no log (see selftest_run) */
/* Event lines are also copied into g_flb for the flash log (see "persistent event log"). */
#define FLB 2048u
static char g_flb[FLB];
static uint32_t g_flh = 0, g_flt = 0;
static uint8_t  g_fl_tee = 0, g_fl_lost = 0;    /* copying this line / a line was lost (buffer full) */
volatile uint8_t  g_fl_on = 1;                 /* L 0|1 */
volatile uint8_t  g_fl_lvl = 0;                /* L v N: flash keeps event lines up to this detail level */
static uint8_t    g_ev_lvl = 0;                /* detail level of the event line being written (0-2) */
volatile uint32_t g_fldrop = 0;
static void fl_c(char c){
    uint32_t n = (g_flh + 1u) & (FLB - 1u);
    if (n == g_flt){ g_fldrop++; g_fl_lost = 1; return; }
    g_flb[g_flh] = c; g_flh = n;
}
/* Drop whole lines when the ring is nearly full. Event lines give up 1 KB earlier than console
 * replies, so a busy reader's log can never crowd out a reply: a dump (~9 lines, ~600 bytes, its
 * longest line ~170) always finds room once the events have stopped at 3 KB. */
static uint8_t g_lb_event = 0;                     /* set by ev_lvl_begin() for the next log_begin() */
static void log_begin(void){
    g_fl_tee = 0;                                  /* console replies are not kept; log_stamp() starts an event */
    uint32_t used = (g_lh - g_lt) & (LOGSZ - 1u);
    g_lskip = (used > LOGSZ - (g_lb_event ? 1024u : 256u));
    g_lb_event = 0;
    if (g_lskip) g_logdrop++;
    if (g_selftest) g_lskip = 1;
}
static void log_c(char c){
    if (!g_lskip){
        uint32_t n = (g_lh + 1u) & (LOGSZ - 1u);
        if (n == g_lt){ g_lskip = 1; g_logdrop++; }   /* full: drop the rest of the line */
        else { g_log[g_lh] = c; g_lh = n; }
    }
    if (g_fl_tee) fl_c(c);
}
static NOINL void log_s(const char *s){ while (*s) log_c(*s++); }
static NOINL void log_u(uint32_t v){
    char b[11]; int n = 0;
    do { b[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) log_c(b[--n]);
}
static NOINL void log_h4(uint32_t v){ for (int i = 3; i >= 0; i--) log_c("0123456789ABCDEF"[(v >> (4 * i)) & 0xF]); }
static inline void log_pump(void){                 /* UART side: one character per call */
    if (!(USART1->ISR & USART_ISR_TXE)) return;
    if (g_unote){ USART1->TDR = (uint8_t)*g_unote++; if (!*g_unote) g_unote = 0; return; }
    if (!g_usb_on && g_lt != g_lh){ USART1->TDR = (uint8_t)g_log[g_lt]; g_lt = (g_lt + 1u) & (LOGSZ - 1u); }
}
/* Cold plug-in on a phone (Android, USB-C OTG): the first enumeration after the phone powers the board
 * fails and the phone gives up, while pressing reset (power already stable) always worked; Windows
 * never showed it. So: not configured 1.5 s after the pull-up came on -> drop it for 50 ms, which the
 * host sees as an unplug + plug-in, like the reset button. Up to 5 tries per power-up / host loss; a
 * plain charger (no host) is left alone after that. Called from usb_pump(), g_ms kept by the caller. */
static uint32_t g_ms;                    /* defined with the clock below (tentative definition) */
static uint32_t g_usbw_t0 = 0;
static uint8_t  g_usbw_tries = 0, g_usbw_off = 0;
static void usb_watch(void){
    if (usb_configured()){ g_usbw_tries = 0; g_usbw_t0 = g_ms; return; }
    if (g_usbw_off){
        if (g_ms - g_usbw_t0 >= 50u){ usb_pullup(1); g_usbw_off = 0; g_usbw_t0 = g_ms; }
    } else if (g_usbw_tries < 5u && g_ms - g_usbw_t0 >= 1500u){
        usb_pullup(0); g_usbw_off = 1; g_usbw_t0 = g_ms; g_usbw_tries++;
    }
}
/* USB side: bus events, then one packet of log (up to 63 bytes) if the IN endpoint is free.
 * Only called while the air is quiet (from console_poll and the blocking dumps); each call is
 * bounded to a couple of us. */
static void usb_pump(void){
    IWDG->KR = 0xAAAAu;
    usb_poll(2);
    usb_watch();
    uint8_t on = usb_live();
    if (on != g_usb_on){
        g_usb_on = on;
        g_unote = on ? "\r\n(log continues on USB)\r\n" : "\r\n(log back on UART)\r\n";
    }
    if (!g_usb_on) return;
    uint32_t room = usb_tx_room();
    if (!room || g_lt == g_lh) return;
    uint8_t b[63]; uint32_t n = 0;
    while (n < room && g_lt != g_lh){ b[n++] = (uint8_t)g_log[g_lt]; g_lt = (g_lt + 1u) & (LOGSZ - 1u); }
    usb_tx(b, n);
}
/* Blocking output for the long dumps (flash log, edge trace): through the ring, waiting for room,
 * so it goes out at USB speed when a host has the port open, else at UART speed as before. */
static void out_c(char c){
    for (;;){
        uint32_t used = (g_lh - g_lt) & (LOGSZ - 1u);
        if (used < LOGSZ - 2u) break;
        log_pump(); usb_pump();
    }
    g_lskip = 0; g_fl_tee = 0;
    log_c(c);
}
static NOINL void out_s(const char *s){ while (*s) out_c(*s++); }
static NOINL void out_u(uint32_t v){
    char b[11]; int n = 0;
    do { b[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) out_c(b[--n]);
}

/* ---------------- protocol event log ----------------
 * Event lines start with "@<ms since boot> " and are what tools/tag_gui.py shows as the tag log.
 * Console replies (MEM, LOCK, FLAGS, STAT, OK, ERR) carry no timestamp.
 *   g_verbose 0  only access / security events (Req_RN, Read, Write, Lock, Access, Kill, Select)
 *             1  + every reply of ours and the ACK that follows (default)
 *             2  + every command heard: Query, QueryRep, QueryAdjust, foreign ACKs, NAK.
 * QueryRep / QueryAdjust that open an empty slot arrive thousands of times a second, more than
 * the UART can carry, so runs of them are counted and written as one "xN" line. */
volatile uint8_t  g_verbose = 1;
static uint32_t g_ms = 0, g_clk_prev = 0, g_clk_acc = 0;
static uint32_t g_co_rep = 0, g_co_adj = 0;
static uint8_t  g_co_updn = 0;
static void clock_update(void){
    IWDG->KR = 0xAAAAu;                  /* watchdog (runs on trial boots only, fwimg.h); no effect otherwise */
    uint32_t now = TIM2->CNT;
    g_clk_acc += now - g_clk_prev; g_clk_prev = now;
    if (g_clk_acc >= 170000u){ g_ms += g_clk_acc / 170000u; g_clk_acc %= 170000u; }
}
static uint32_t g_stamp_ms = 0;          /* nonzero: the next stamp shows this time (deferred lines) */
static void log_stamp(void){
    clock_update();
    /* event lines go to the flash log too - by default only the level-0 ones (access / security,
     * calibration, boot): every reply at level 1 would wear the log pages out in days of inventory */
    g_fl_tee = (uint8_t)(g_fl_on && !g_selftest && g_ev_lvl <= g_fl_lvl);
    g_ev_lvl = 0;
    if (g_fl_tee && g_fl_lost && ((g_flt - g_flh - 1u) & (FLB - 1u)) > 40u){
        const char *m = "@? (flash log: lines lost, buffer full)\r\n";
        while (*m) fl_c(*m++);
        g_fl_lost = 0;
    }
    log_c('@'); log_u(g_stamp_ms ? g_stamp_ms : g_ms); log_c(' '); g_stamp_ms = 0;
}
static void co_flush(void){
    if (!(g_co_rep | g_co_adj)) return;
    log_begin(); g_ev_lvl = 2; log_stamp(); log_s("RX");
    if (g_co_rep){ log_s(" QREP x"); log_u(g_co_rep); }
    if (g_co_adj){ log_s(" QADJ x"); log_u(g_co_adj); log_s(" updn="); log_u(g_co_updn); }
    log_s(" (no reply from us)\r\n");
    g_co_rep = g_co_adj = 0;
}
static void ev_lvl_begin(uint8_t lvl){ co_flush(); g_lb_event = 1; log_begin(); g_ev_lvl = lvl; log_stamp(); }
static void ev_begin(void){ ev_lvl_begin(0); }
static NOINL void log_h8(uint32_t v){ log_h4(v >> 16); log_h4(v & 0xFFFFu); }

static const char *cmd_name(gen2_cmd_type_t t){
    switch (t){
    case CMD_QUERY: return "QUERY"; case CMD_QUERYADJ: return "QUERYADJUST";
    case CMD_QUERYREP: return "QUERYREP"; case CMD_ACK: return "ACK";
    case CMD_NAK: return "NAK"; case CMD_SELECT: return "SELECT"; default: return "UNKNOWN";
    }
}

/* ---------------- raw interval trace (debug) ----------------
 * One-shot record of every captured edge interval (0.1us units, clamped) plus TX markers, dumped
 * on the UART when full (blocks ~1 s). Idle at boot; armed by the console command "a" (or over SWD
 * by writing g_trace_n = 0). */
#define TRACE_N   1000u     /* 2000 until 2026-11-23: RAM (the self-tests also use it as scratch, below) */
#define TR_RN16   0xFFFFu
#define TR_EPC    0xFFFEu
#define TR_RESYNC 0xFFFDu
static uint16_t g_trace[TRACE_N];
/* Scratch for the self-tests (t, B t), the ADC captures (A, B c) and the 6B command test's save
 * area, inside the trace buffer: none of them runs while a trace is being recorded - the self-tests
 * disarm it first, since their synthetic edges go through rx_edge(), which records into it.
 *   Gen2 self-test: g_stb 0-199, decode bits 200-759, Select bits 760-959, reply bits 960-1039
 *   6B receiver test: half-bits 0-404;  6B command test: saved image 1024-1275 */
#define SCRATCH   ((uint8_t *)g_trace)
#define SCRATCH_N (2u * TRACE_N)
_Static_assert(SCRATCH_N >= 1276u, "self-test scratch does not fit in the trace buffer");
volatile uint32_t g_trace_n = TRACE_N + 1u;   /* TRACE_N+1 = idle */
/* Another user is about to write the trace buffer: a 6B reply capture held there (B c d) is gone */
static void scratch_taken(void);
volatile uint8_t  g_trace_on_secured = 0;      /* 1 (SWD): start the trace when Access succeeds */
static inline void trace(uint32_t v){ if (g_trace_n < TRACE_N) g_trace[g_trace_n++] = (uint16_t)v; }
static inline void trace_iv(uint32_t d){ uint32_t t = d / 17u; trace(t > 0xFFF0u ? 0xFFF0u : t); }
static uint32_t g_trace_len = TRACE_N;   /* entries to dump: all, or what "a d" found captured */
static void trace_dump(void){
    out_s("TRACE");
    for (uint32_t i = 0; i < g_trace_len; i++){ out_c(i % 20u ? ' ' : '\n'); out_u(g_trace[i]); }
    out_s("\nTRACE_END\r\n");
    g_trace_n = TRACE_N + 1u;
}

/* ---------------- RX front end (unchanged from the verified step-1 receiver) ---------------- */
static uint16_t adc_peak(uint32_t samples){
    uint16_t pk = 0;
    for (uint32_t i = 0; i < samples; i++){ uint16_t v = adc_wait_sample(); if (v > pk) pk = v; }
    return pk;
}
/* Peak over `samples`, stopping early (returning 0) as soon as the comparator captures an edge. */
static uint16_t adc_peak_or_edge(uint32_t samples){
    uint16_t pk = 0;
    for (uint32_t i = 0; i < samples; i++){
        if (TIM2->SR & TIM_SR_CC1IF_Msk) return 0;
        uint16_t v = adc_wait_sample(); if (v > pk) pk = v;
    }
    return pk;
}
static uint16_t adc_mean(uint32_t samples){
    uint32_t s = 0; for (uint32_t i = 0; i < samples; i++) s += adc_wait_sample();
    return (uint16_t)(s / samples);
}
static void dac3_set(uint16_t code){
    RCC->AHB2ENR |= RCC_AHB2ENR_DAC3EN; (void)RCC->AHB2ENR;
    DAC3->MCR = (DAC3->MCR & ~(7u << 0)) | (3u << 0);   /* on-chip, unbuffered */
    DAC3->DHR12R1 = code & 0x0FFF;
    DAC3->CR |= (1u << 0);
    for (volatile int i = 0; i < 2000; i++) { }
}
static void comp1_init(void){
    uint32_t csr = (4u << 4) | (0u << 8) | (3u << 16);  /* INMSEL=DAC3_CH1, INPSEL=PA1, HYST=high */
    COMP1->CSR = csr; COMP1->CSR = csr | 1u;
    for (volatile int i = 0; i < 2000; i++) { }
}
static void tim2_ic_init(void){
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN; (void)RCC->APB1ENR1;
    TIM2->CR1 = 0; TIM2->PSC = 0; TIM2->ARR = 0xFFFFFFFFu;
    TIM2->TISEL = (TIM2->TISEL & ~0xFu) | 1u;
    /* IC on TI1. Input filter IC1F=11 (fDTS/16, N=6): a level must hold 565 ns to count. Without
     * it (IC1F=3, 47 ns) a strong carrier made the comparator chatter on every edge and the
     * captures overran (hundreds of lost edges per test on the YRM100 at 26 dBm). The shortest
     * PIE low pulse is 2 us, so nothing real is filtered; every edge is delayed equally. */
    TIM2->CCMR1 = (1u << 0) | (11u << 4);
    TIM2->CCER = (1u << 0) | (1u << 1);                 /* CC1E, falling */
    TIM2->EGR = 1u; TIM2->SR = 0; TIM2->CR1 = 1u;
}

/* ---------------- TX back-scatter engine ---------------- */
static void tx_init(void){
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN; (void)RCC->APB2ENR;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN; (void)RCC->AHB1ENR;
    DMAMUX1_Channel0->CCR = 46u;                        /* TIM1_UP request */
    DMA1_Channel1->CPAR = (uint32_t)&GPIOA->ODR + 1u;   /* ODR bits 8..15 */
    /* DIR=mem->periph(bit4), MINC(bit7), 8-bit both sides, PL=very high(3<<12) */
    DMA1_Channel1->CCR = (1u << 4) | (1u << 7) | (3u << 12);
    TIM1->PSC = 0;
    GPIOA->BSRR = BSRR_OPEN;
}
/* Arm the level stream: nlev bytes, timer reload `arr` (tick = 1/(2*BLF)). Nothing moves
 * until tx_go(), so all the setup cost is paid before the T1 wait instead of after it. */
static void tx_arm(const uint8_t *buf, uint32_t nlev, uint32_t arr){
    TIM1->CR1 = 0;
    TIM1->ARR = arr;
    TIM1->CNT = 0;
    DMA1_Channel1->CCR &= ~1u;
    DMA1_Channel1->CMAR = (uint32_t)buf;
    DMA1_Channel1->CNDTR = nlev;
    DMA1->IFCR = 0xFu;                                  /* clear ch1 flags */
    DMA1_Channel1->CCR |= 1u;                           /* enable DMA */
    TIM1->DIER |= TIM_DIER_UDE_Msk;
}
/* Start the stream; returns the TIM2 timestamp of the start so the fire offset can be logged. */
static inline uint32_t tx_go(void){
    uint32_t t = TIM2->CNT;
    TIM1->CR1 |= 1u;                                    /* CEN: update events pace the DMA */
    return t;
}
static uint32_t g_txend = 0;                            /* TIM2 time our last reply ended */
static uint32_t g_led_until_tx = 0;
static void tx_wait(void){
    while (DMA1_Channel1->CNDTR) { }                    /* wait for the stream to drain */
    g_txend = TIM2->CNT;
    g_led_until_tx = g_ms + 50u;                        /* mode LED: activity flash */
    TIM1->CR1 &= ~1u;
    TIM1->DIER &= ~TIM_DIER_UDE_Msk;
    DMA1_Channel1->CCR &= ~1u;
    GPIOA->BSRR = BSRR_OPEN;                            /* park open */
}

/* Encode `bits` (Miller/FM0 per m,trext) into level bytes at dst and return the count
 * (0 if it would not fit in `cap`).
 * One trailing OPEN byte is appended: the stream is torn down the instant the last one is
 * written, so without it the final half-period would be cut to a few cycles. */
static uint32_t reply_levels(size_t nbits, uint8_t m, uint8_t trext){
    /* lead/pilot + preamble + payload + dummy, times levels per bit (FM0 2, Miller 2*M) */
    size_t per = (m == 0) ? 2u : (size_t)(2u << m);
    return (uint32_t)((m == 0) ? ((trext ? 12u : 0u) + 6u + nbits + 1u) * per
                               : ((trext ? 16u : 4u) + 6u + nbits + 1u) * per);
}
static uint32_t build_reply(uint8_t *dst, size_t cap, const uint8_t *bits, size_t nbits, uint8_t m, uint8_t trext){
    /* gen2_encode ignores its cap, so size the result first. */
    size_t need = reply_levels(nbits, m, trext);
    if (need + 1u > cap) return 0;
    size_t nl = gen2_encode_to(bits, nbits, m, trext, dst, cap, LV_OPEN, LV_SHORT);
    dst[nl++] = LV_OPEN;
    return (uint32_t)nl;
}
/* Encode the PC+EPC+CRC reply for the current link setting (slow: only when the setting changes). */
static uint16_t g_thr = 0, g_thr_pk = 0; /* comparator threshold and the carrier peak it was set for */
static uint16_t g_thr_saved_pk = 0;      /* carrier peak of the threshold stored with the image */
static uint8_t  g_thr_ok = 0;
volatile uint32_t g_ncal_reuse = 0, g_ncal_raise = 0;
static uint16_t g_rx_pk = 0;            /* highest 4-sample ADC mean since the carrier appeared (main loop) */
static uint16_t g_pk4[4];               /* the last 4 ADC samples taken for it */
static uint8_t  g_pk4i = 0;
/* Last slow step that held the main loop (for diagnosing lost edges). */
static const char *g_slow = "none";
static uint32_t g_slow_at = 0;
static void slow_done(const char *what){ clock_update(); g_slow = what; g_slow_at = g_ms; }
/* Reply bits (one byte per bit) for the reply being built: shared by prep_epc, send_epc's fault and
 * truncated forms, Read and the 6B READ_VARIABLE, which are only ever used one after another (send_epc
 * calls prep_epc first, which is done with it before send_epc builds its own). Five static buffers of
 * 224-561 bytes until 2026-11-23. */
#define RBITS_N (1u + 16u * READ_WORDS_MAX + 32u)
_Static_assert(RBITS_N >= 16u + 8u * GEN2_EPC_MAX_BYTES + 16u, "shared reply buffer too small for an EPC reply");
static uint8_t g_rbits[RBITS_N];
static void prep_epc(void){
    uint8_t *eb = g_rbits; const size_t ebn = sizeof g_rbits;
    size_t en = gen2_build_epc_reply(&g_cfg, eb, ebn);
    g_epc_nlev = build_reply(g_bsrr_epc, EPCLV, eb, en, g_prep_m, g_prep_trext);
    if (!g_epc_nlev && g_have_link){
        ev_begin(); log_s("EPC reply too long for this link (EPC "); log_u(8u * g_cfg.epc_len);
        log_s(" bits, M="); log_u(g_prep_m); log_s(") - the tag cannot answer ACKs\r\n");
    }
    g_epc_dirty = 0;
    slow_done("EPC re-encode");
}
/* Fill the dynamic buffer once per link setting so its payload-independent head (pilot +
 * preamble) is valid before any dynamic reply starts playing. */
static void prep_dyn_head(void){
    static const uint8_t z[16];
    build_reply(g_bsrr_dyn, DYNLV, z, 16, g_prep_m, g_prep_trext);
}

/* ---------------- bit helpers ---------------- */
static uint32_t bv(const uint8_t *b, size_t s, size_t len){
    uint32_t v = 0; for (size_t i = 0; i < len; i++) v = (v << 1) | (b[s + i] & 1u); return v;
}
static void put_bits(uint8_t *b, size_t *n, uint32_t v, int len){
    for (int i = len - 1; i >= 0; i--) b[(*n)++] = (uint8_t)((v >> i) & 1u);
}
/* CRC-16 over a bit string (not byte aligned). A string that already carries its CRC leaves
 * the residue 0x1D0F; a reply appends the ones-complement of this value. */
static uint16_t crc16_bits(const uint8_t *b, size_t n){
    uint16_t c = 0xFFFFu;
    for (size_t i = 0; i < n; i++){
        uint16_t x = (uint16_t)(((c >> 15) ^ b[i]) & 1u);
        c = (uint16_t)(c << 1); if (x) c ^= 0x1021u;
    }
    return c;
}

/* ---------------- memory map ---------------- */
static uint32_t bank_len(uint8_t bank){                 /* words */
    switch (bank){ case 0: return g_res_len;
    case 1: return 2u + ((g_epc_mem > g_cfg.epc_len / 2u) ? g_epc_mem : g_cfg.epc_len / 2u); case 2: return g_tid_len; default: return g_user_len; }
}
static uint16_t stored_crc(void);
static uint8_t bank_word(uint8_t bank, uint32_t a, uint16_t *w){
    if (a >= bank_len(bank)) return 0;
    switch (bank){
    case 0: *w = g_reserved[a]; break;
    case 1: *w = (a == 0) ? stored_crc() : (a == 1) ? g_cfg.pc
                 : (uint16_t)((g_cfg.epc[2u * (a - 2u)] << 8) | g_cfg.epc[2u * (a - 2u) + 1u]); break;
    case 2: *w = g_tid[a]; break;
    default: *w = g_user[a]; break;
    }
    return 1;
}
/* StoredCRC (EPC bank word 0): ones-complement CRC-16 over the PC and the EPC words it covers,
 * computed when asked so it always matches what is stored. */
static uint16_t stored_crc(void){
    uint8_t buf[2 + GEN2_EPC_MAX_BYTES];
    buf[0] = (uint8_t)(g_cfg.pc >> 8); buf[1] = (uint8_t)g_cfg.pc;
    for (uint32_t i = 0; i < g_cfg.epc_len; i++) buf[2 + i] = g_cfg.epc[i];
    return (uint16_t)~gen2_crc16(buf, 2u + g_cfg.epc_len);
}
/* PC bits the tag manages itself (Gen2 6.3.2.1.2.2): UMI (bit 15h = 0x0400) says whether User
 * memory exists - "fixed" method: 1 while the tag offers User memory - and XI (bit 16h = 0x0200)
 * is 0 because there is no XPC_W1. A reader writing the PC cannot change either. */
static void pc_fix(void){
    uint16_t pc = (uint16_t)((g_cfg.pc & ~0x0600u) | (g_user_len ? 0x0400u : 0u));
    if (pc != g_cfg.pc){ g_cfg.pc = pc; g_epc_dirty = 1; }
}
/* Would a write to this word be accepted? 0 or a Gen2 error code. No side effects. */
static uint8_t bank_check(uint8_t bank, uint32_t a){
    switch (bank){
    case 0: return (a >= g_res_len) ? 0x03u : 0u;
    case 1: return (a == 0) ? 0x04u : (a >= 2u + EPC_WORDS_MAX) ? 0x03u : 0u;
    case 2: return 0x04u;
    default: return (a >= g_user_len) ? 0x03u : 0u;
    }
}
/* Returns 0 on success or a Gen2 error code (0x03 memory overrun, 0x04 memory locked). */
static uint8_t bank_write(uint8_t bank, uint32_t a, uint16_t w){
    g_nv_dirty = 1;
    switch (bank){
    case 0: if (a >= g_res_len) return 0x03; g_reserved[a] = w; return 0;
    case 1:
        if (a == 0) return 0x04;                        /* StoredCRC is computed, not written */
        if (a == 1){                                    /* PC: its length field sets the EPC length */
            uint32_t words = w >> 11; if (words > EPC_WORDS_MAX) return 0x03;
            g_cfg.pc = w; g_cfg.epc_len = (uint8_t)(words * 2u);
            pc_fix();
        } else {
            if (a >= 2u + EPC_WORDS_MAX) return 0x03;
            g_cfg.epc[2u * (a - 2u)] = (uint8_t)(w >> 8); g_cfg.epc[2u * (a - 2u) + 1u] = (uint8_t)w;
        }
        g_epc_dirty = 1; return 0;
    case 2: return 0x04;                                /* TID is read-only */
    default: if (a >= g_user_len) return 0x03; g_user[a] = w; return 0;
    }
}
/* Draw the next RN16 and pre-encode it for the link parameters of the last Query. */
static void prep_reply(void){
    uint16_t rn16 = gen2_rn16(&g_tag);
    uint8_t rb[16]; size_t rnb = gen2_build_rn16_bits(rn16, rb, 16);
    g_prep_nlev = build_reply(g_bsrr, RNLV, rb, rnb, g_prep_m, g_prep_trext);
    g_prep_rn16 = rn16; g_prep_ok = 1;
}

/* TIM1 reload for 2*BLF from the measured TRcal (cycles) and DR. BLF = DR/TRcal, tick = TRcal/(2*DR). */
static uint32_t arr_from_trcal(uint32_t trcal_cyc, uint8_t dr){
    uint32_t tick = dr ? (trcal_cyc * 3u) / 128u    /* DR = 64/3 */
                       : (trcal_cyc) / 16u;         /* DR = 8    */
    return tick ? tick - 1u : 1u;
}

/* RTcal used for the data-0 / data-1 decision (pivot = RTcal/2).
 * Edges are captured at the start of each symbol's low pulse, so g_iv[1] only equals RTcal if
 * the frame-sync symbols have the same pulse width - and this reader's Select frames do not
 * (38/58us where other commands measure 30/62us), which left the pivot 4us above a data-0.
 * The sum of the first two intervals does not depend on that shared edge:
 *     iv0 + iv1 = delimiter (12.5us, fixed) + (Tari - PW) + RTcal
 * On every link measured (Tari 6.25 / 12.5 / 25us) Tari - PW is ~0.73 Tari and RTcal is 2.5 Tari,
 * so RTcal = 0.78 x (iv0 + iv1 - 12.5us); with RTcal = 3 Tari the result is still within 4%. */
static inline uint32_t rtcal_est(void){
    uint32_t sum = g_iv[0] + g_iv[1], delim = (125u * CYC_US) / 10u;
    return (sum > delim) ? ((sum - delim) * 25u) / 32u : g_iv[1];
}

/* Decode the n captured intervals into a command. No I/O - safe inside the T1 window. */
static void parse_frame(uint32_t n, gen2_cmd_t *out){
    uint32_t rtcal = rtcal_est();
    uint32_t skip = (g_iv[2] > g_iv[1]) ? 3u : 2u;
    uint8_t bits[MAXSYM];
    size_t nb = (n > skip) ? gen2_pie_classify(&g_iv[skip], n - skip, rtcal, bits) : 0;
    gen2_parse_cmd(bits, nb, out);
}
/* ---------------- inventory state machine ---------------- */
typedef enum { ST_READY, ST_ARBITRATE, ST_REPLY, ST_ACKED, ST_OPEN, ST_SECURED } tag_state_t;
static tag_state_t g_state = ST_READY;
static uint8_t  g_q = 0, g_session = 0;
static uint8_t  g_inv[4];                /* inventoried flag per session: 0 = A, 1 = B */
static uint16_t g_slot = 0;
volatile uint8_t  g_force = 0;           /* 1 = reply to every Query, ignore slot and flags */
volatile uint32_t g_npor = 0, g_nquery = 0, g_nqadj = 0, g_nflip = 0, g_nlate = 0;
volatile uint32_t g_rn_at_q[16];         /* how many RN16s went out at each Q */

/* Carrier went away: a passive tag loses power, so state and flags start over. */
/* Flag persistence (Gen2 Table 6.20 and 6.3.2.2):
 *   S0  back to A whenever power is lost
 *   S1  back to A once it has been B for g_s1_ms (standard: 0.5-5 s), powered or not; applied
 *       at the start of a round (Query / Select), never in the middle of one
 *   S2, S3, SL   survive a power loss shorter than g_s23_ms (standard: more than 2 s)
 * g_persist = 0 gives the old behaviour: every flag clears on any power loss. */
volatile uint8_t  g_persist = 1;
volatile uint32_t g_s1_ms = 2000, g_s23_ms = 3000;
static uint32_t g_s1_set_at = 0, g_off_at = 0;
static uint8_t  g_power_check = 0;
/* When the carrier came back after the last loss (first edge, from rx_edge). The unpowered time
 * is g_on_at - g_off_at; it must be settled before the next loss overwrites g_off_at, because
 * readers like the ES-F3105U drop the carrier for a few ms right before their first Query - with
 * "now - last loss" a long off period followed by that short gap never expired S2/S3/SL. */
static uint32_t g_on_at = 0;
static volatile uint8_t g_on_seen = 0;
/* Optional security timeout (6.3.2.5): after a wrong Access or Kill password, refuse those
 * commands with error 08h for g_sectimeout_ms. 0 = off (default, so readers can retry freely). */
volatile uint32_t g_sectimeout_ms = 0;
static uint32_t g_sec_until = 0;
static uint8_t  g_sec_active = 0;
static void clock_update(void);
static void flags_expire_s23(void);
static void inv_write(uint8_t session, uint8_t val){
    if (session == 1u && val) g_s1_set_at = g_ms;
    g_inv[session] = val;
}
static void tag_power_reset(void){
    g_state = ST_READY; g_awaiting = 0; g_acc_step = g_kill_step = 0; g_qt_vol_valid = 0;
    g_trunc = 0; g_round_trunc = 0; g_t2_armed = 0;          /* a tag powers up with Truncate=0 */
    g_inv[0] = 0;
    if (!g_persist){ g_inv[1] = g_inv[2] = g_inv[3] = 0; g_sl = 0; return; }
    clock_update(); flags_expire_s23();
    g_off_at = g_ms; g_on_seen = 0; g_power_check = 1;
}
/* Settle the previous power loss: S2 / S3 / SL go back to A / ~SL if the tag was unpowered for
 * longer than g_s23_ms (from the loss until the carrier came back, or until now if it has not). */
static void flags_expire_s23(void){
    if (!g_power_check) return;
    uint32_t off = (g_on_seen ? g_on_at : g_ms) - g_off_at;
    g_power_check = 0; g_on_seen = 0;
    if (off > g_s23_ms && (g_inv[2] | g_inv[3] | g_sl)){
        g_inv[2] = g_inv[3] = 0; g_sl = 0;
        ev_begin(); log_s("FLAGS S2/S3/SL back to A / ~SL: unpowered "); log_u(off); log_s(" ms\r\n");
    }
}
/* Start of a round: apply the persistence rules that have come due. */
static void flags_refresh(void){
    if (!g_persist) return;
    clock_update();
    flags_expire_s23();
    if (g_inv[1] && g_ms - g_s1_set_at > g_s1_ms){
        g_inv[1] = 0;
        ev_begin(); log_s("FLAGS S1 back to A after "); log_u(g_ms - g_s1_set_at); log_s(" ms\r\n");
    }
}
static uint8_t sec_timeout_now(void){
    if (!g_sec_active) return 0;
    clock_update();
    if ((int32_t)(g_ms - g_sec_until) >= 0){ g_sec_active = 0; return 0; }
    return 1;
}
static void sec_timeout_start(void){
    if (!g_sectimeout_ms) return;
    clock_update(); g_sec_until = g_ms + g_sectimeout_ms; g_sec_active = 1;
}
static uint8_t new_slot(void){
    g_slot = (uint16_t)(gen2_rn16(&g_tag) & ((1u << g_q) - 1u));
    return g_slot == 0;
}
/* Clock out an armed-and-waited reply. ts = last edge of the command being answered.
 * Returns the offset from ts to stream start in us. */
/* ---------------- fault injection ----------------
 * Make the tag misbehave on purpose, to see how a reader copes. One rule per kind of reply:
 *   action   silent     no reply at all
 *            badcrc     reply with a wrong CRC-16 (not for RN16, which has none)
 *            error      answer with the Gen2 error reply carrying code `param` (access commands)
 *            late       start the reply `param` microseconds late
 *            wrongdata  Read: first word XOR `param`, CRC still valid. Write / BlockWrite: store
 *                       the data XOR `param` but report success. EPC: one EPC bit flipped.
 *            nostore    Write / BlockWrite / Lock / Kill: report success, change nothing
 *   count    apply to the next `count` matching replies, then disarm (0 = until cleared)
 *   pct      apply to this percentage of them at random (0 = all)
 * RAM only: cleared by "x clear", a factory reset or an MCU reset, and shown in the dump. */
enum { FK_RN16, FK_EPC, FK_REQRN, FK_READ, FK_WRITE, FK_LOCK, FK_KILL, FK_ACCESS, FK_N };
enum { FA_NONE, FA_SILENT, FA_BADCRC, FA_ERROR, FA_LATE, FA_WRONGDATA, FA_NOSTORE, FA_N };
static const char *const fk_name[FK_N] = { "rn16", "epc", "reqrn", "read", "write", "lock", "kill", "access" };
static const char *const fa_name[FA_N] = { "none", "silent", "badcrc", "error", "late", "wrongdata", "nostore" };
typedef struct { uint8_t action, pct; uint16_t param, count; } fault_t;
static fault_t g_fault[FK_N];
static uint8_t  g_fa = FA_NONE;          /* fault picked for the reply now being built */
static uint16_t g_fa_param = 0;
static uint32_t g_late_cyc = 0;          /* extra delay for the next reply */
extern volatile uint8_t g_sniff;         /* Gen2 sniffer (experimental), further down */
volatile uint32_t g_nfault = 0;
static void fault_clear(void){ for (int i = 0; i < FK_N; i++) g_fault[i].action = FA_NONE; g_fa = FA_NONE; g_late_cyc = 0; }
/* Decide whether the rule for this kind of reply applies now; leaves the choice in g_fa. */
static uint8_t fault_take(uint8_t kind){
    fault_t *f = &g_fault[kind];
    g_fa = FA_NONE; g_late_cyc = 0;
    if (f->action == FA_NONE) return FA_NONE;
    if (f->pct && (gen2_rn16(&g_tag) % 100u) >= f->pct) return FA_NONE;
    g_fa = f->action; g_fa_param = f->param; g_nfault++;
    if (g_fa == FA_LATE) g_late_cyc = (uint32_t)f->param * CYC_US;
    if (f->count && --f->count == 0) f->action = FA_NONE;
    return g_fa;
}
/* Logged after the reply (or the silence), never inside T1. */
static void fault_log(uint8_t kind){
    if (g_fa == FA_NONE) return;
    ev_begin(); log_s("FAULT injected: "); log_s(fk_name[kind]); log_c(' '); log_s(fa_name[g_fa]);
    log_s(" param="); log_h4(g_fa_param); log_s(g_fault[kind].action ? "\r\n" : " (rule now used up)\r\n");
    g_fa = FA_NONE;
}

/* Self-test: replies are captured here instead of transmitted (see selftest_run). */
static const uint8_t *g_st_buf = 0;
static uint32_t g_st_n = 0;
static uint8_t  g_st_trext = 0;

static uint32_t fire(const uint8_t *buf, uint32_t nlev, uint32_t ts){
    if (!nlev || g_sniff) return 0;                     /* (sniff mode: never answer) */                                /* reply does not fit this link setting */
    if (g_selftest){ g_st_buf = buf; g_st_n = nlev; g_st_trext = g_prep_trext; g_late_cyc = 0; return fire_delay() / CYC_US; }
    tx_arm(buf, nlev, g_arr);
    uint32_t fire_at = ts + fire_delay() + g_late_cyc;
    while ((int32_t)(TIM2->CNT - fire_at) < 0) { }
    uint32_t t0 = tx_go();
    tx_wait();
    TIM2->SR = 0; (void)TIM2->CCR1;                     /* flush our own backscatter edges */
    uint32_t off = (t0 - ts) / CYC_US;
    if ((t0 - ts) > fire_delay() + 2u * CYC_US && !g_late_cyc) g_nlate++;
    g_late_cyc = 0;
    return off;
}
/* by = command that opened the slot: 'Q'uery, query'R'ep, query'A'djust. */
static void send_rn16(uint32_t ts, char by){
    if (!g_prep_ok) prep_reply();                       /* normally pre-encoded; else this one is late */
    uint8_t fa = fault_take(FK_RN16);
    uint32_t off = (fa == FA_SILENT) ? 0u : fire(g_bsrr, g_prep_nlev, ts);
    g_sent_rn16 = g_prep_rn16; g_prep_ok = 0; g_awaiting = 1;
    g_state = ST_REPLY; g_txcount++; g_rn_at_q[g_q & 15u]++; g_t2_armed = 1;
    trace(TR_RN16);
    fault_log(FK_RN16);
    if (g_verbose == 0) return;
    ev_lvl_begin(1);                                    /* RAM only: the ACK can start 15us from now */
    log_s("TX RN16="); log_h4(g_sent_rn16); log_s(" by="); log_c(by);
    log_s(" q="); log_u(g_q); log_s(" off_us="); log_u(off); log_s("\r\n");
}
/* Send reply bits that were only just built. The stream starts on time playing the buffer's
 * already-valid head (pilot + preamble) while the payload is encoded behind it; the encoder
 * rewrites the head with identical bytes, so the race is benign as long as encoding finishes
 * before the head has played out. Encoding costs ~(30 + 5 x levels-per-bit) cycles per bit
 * (measured: a 32-word FM0 Read encoded up front started 71us late). If the head is too short
 * for that, or differs (ext = delayed-reply form, which always has the pilot tone, on a link
 * without it), the reply is encoded first and starts late - allowed for delayed replies only. */
static uint32_t send_dyn(const uint8_t *bits, size_t nbits, uint32_t ts, uint8_t ext){
    if (g_sniff) return 0;                              /* sniff mode: never answer */
    uint8_t trext = ext ? 1u : g_prep_trext;
    uint32_t need = reply_levels(nbits, g_prep_m, trext);
    if (need + 1u > DYNLV) return 0;
    if (g_selftest){
        g_st_n = build_reply(g_bsrr_dyn, DYNLV, bits, nbits, g_prep_m, trext);
        g_st_buf = g_bsrr_dyn; g_st_trext = trext; g_late_cyc = 0;   /* head is rebuilt when the test ends */
        return fire_delay() / CYC_US;
    }
    uint32_t lpb = (g_prep_m == 0) ? 2u : (2u << g_prep_m);
    uint32_t head_lv = ((g_prep_m == 0) ? ((trext ? 12u : 0u) + 6u) : ((trext ? 16u : 4u) + 6u)) * lpb;
    uint32_t enc_cyc = (uint32_t)nbits * (30u + 5u * lpb) + 3000u;
    uint8_t pre = (trext != g_prep_trext) || (enc_cyc * 4u > head_lv * (g_arr + 1u) * 3u);
    if (pre) build_reply(g_bsrr_dyn, DYNLV, bits, nbits, g_prep_m, trext);
    tx_arm(g_bsrr_dyn, need + 1u, g_arr);
    uint32_t fire_at = ts + fire_delay() + g_late_cyc + (ext ? g_dly_us * CYC_US : 0u);
    while ((int32_t)(TIM2->CNT - fire_at) < 0) { }
    uint32_t t0 = tx_go();
    if (!pre) build_reply(g_bsrr_dyn, DYNLV, bits, nbits, g_prep_m, trext);
    tx_wait();
    TIM2->SR = 0; (void)TIM2->CCR1;
    if (pre) prep_dyn_head();                           /* put the normal head back */
    uint32_t off = (t0 - ts) / CYC_US;
    if ((t0 - ts) > fire_delay() + (ext ? g_dly_us * CYC_US : 0u) + 2u * CYC_US && !g_late_cyc) g_nlate++;
    g_late_cyc = 0;
    return off ? off : 1u;
}
static void send_epc(uint32_t ts){
    if (g_epc_dirty) prep_epc();                        /* EPC bank just written: this one is late */
    uint8_t fa = fault_take(FK_EPC);
    uint32_t off;
    if (fa == FA_SILENT) off = 0;
    else if (fa == FA_BADCRC || fa == FA_WRONGDATA){    /* rebuilt on the fly instead of the stored stream */
        uint8_t *eb = g_rbits;
        size_t en = gen2_build_epc_reply(&g_cfg, eb, sizeof g_rbits);
        if (fa == FA_BADCRC) eb[en - 1u] ^= 1u;
        else if (en > 48u){                             /* flip the EPC's last bit and re-do the CRC */
            eb[en - 17u] ^= 1u;
            uint16_t c = (uint16_t)~crc16_bits(eb, en - 16u); size_t k = en - 16u; put_bits(eb, &k, c, 16);
        }
        off = send_dyn(eb, en, ts, 0);
    }
    else if (g_round_trunc && g_state < ST_OPEN){
        /* truncated reply: 00000 in place of the PC, the EPC after the Select mask, and a
         * PacketCRC over the backscattered bits (Table 6.17) */
        uint8_t *tb = g_rbits;                          /* 5 + 8 x EPC bytes + 16 */
        size_t n = 0, ebits = 8u * g_cfg.epc_len;
        put_bits(tb, &n, 0, 5);
        for (size_t i = g_trunc_bit; i < ebits; i++) tb[n++] = (uint8_t)((g_cfg.epc[i >> 3] >> (7u - (i & 7u))) & 1u);
        put_bits(tb, &n, (uint16_t)~crc16_bits(tb, n), 16);
        off = send_dyn(tb, n, ts, 0);
    }
    else off = fire(g_bsrr_epc, g_epc_nlev, ts);
    g_awaiting = 0; if (g_state < ST_OPEN){ g_state = ST_ACKED; g_t2_armed = 1; }
    g_nack++; g_nmatch++; g_nepc++;
    trace(TR_EPC);
    fault_log(FK_EPC);
    if (g_verbose == 0) return;
    ev_lvl_begin(1);
    log_s("ACK RN16="); log_h4(g_sent_rn16); log_s(g_round_trunc ? " MATCH -> TX truncated EPC off_us=" : " MATCH -> TX EPC off_us="); log_u(off);
    log_s(" tx="); log_u(g_txcount); log_s(" epc="); log_u(g_nepc); log_s("\r\n");
}
/* Leaving the acknowledged state on the reader's next slot command = we were read: flip the flag. */
static void flip_inventoried(void){
    inv_write(g_session, (uint8_t)!g_inv[g_session]); g_nflip++; g_state = ST_READY;
}

/* Each handler returns 1 if it transmitted (the caller then resyncs the edge capture). */
/* The reader started a two-step password command and never sent the second half. */
static void pw_abandoned(void){
    if (g_acc_step | g_kill_step){
        ev_begin(); log_s(g_acc_step ? "ACCESS" : "KILL"); log_s(" abandoned after the first half (upper half=");
        log_h4(g_pw_hi); log_s(")\r\n");
    }
    g_acc_step = g_kill_step = 0;
}
/* Set the reply link from a frame that carries TRcal (Query, NXP EAS_Alarm) and its DR / M /
 * TRext, and learn the receive / reply timing from its `n` intervals. */
static void link_learn(uint8_t dr, uint8_t m, uint8_t trext, uint32_t n){
    if (!g_have_link || m != g_prep_m || trext != g_prep_trext){
        g_prep_m = m; g_prep_trext = trext; g_have_link = 1;
        g_prep_ok = 0; prep_epc(); prep_dyn_head();     /* slow: only when the link setting changes */
    }
    g_arr = arr_from_trcal(g_iv[2], dr);
    {   /* learn the receive / reply timing of this link */
        uint32_t tari = g_iv[3], rtcal = rtcal_est(), tpri = 2u * (g_arr + 1u);
        for (uint32_t i = 4; i < n; i++) if (g_iv[i] < tari) tari = g_iv[i];   /* a data-0 */
        uint32_t t1 = (rtcal > 10u * tpri) ? rtcal : 10u * tpri;
        /* First visible MOD edge after the timer starts: Miller replies begin with an idle
         * half-period (edge after 2 ticks = Tpri), FM0 replies with a reflecting one (edge after
         * 1 tick = Tpri/2). Using Tpri for FM0 started replies Tpri/2 early - harmless at
         * 200 kHz, but 12.5 us at the FM-5XX's 40 kHz put them before T1(min). */
        uint32_t first_edge = (m == 0) ? tpri / 2u : tpri;
        g_fire_cyc = tari / 2u + t1 - first_edge;
        g_gap_min = g_iv[2] + g_iv[2] / 9u; g_badframes = 0;
    }
}
static uint8_t on_query_inner(const gen2_cmd_t *c, uint32_t ts){
    g_nquery++;
    pw_abandoned();
    if (g_killed){ g_state = ST_READY; return 0; }
    link_learn(c->dr, c->m, c->trext, 25u);
    {   /* report the link whenever the reader changes it */
        static uint32_t last_trcal = 0; static uint8_t last_mode = 0xFF;
        uint32_t trcal = g_iv[2] / CYC_US; uint8_t mode = (uint8_t)((c->dr << 3) | (c->m << 1) | c->trext);
        if (mode != last_mode || trcal > last_trcal + 3u || trcal + 3u < last_trcal){
            last_mode = mode; last_trcal = trcal;
            ev_begin(); log_s("LINK M="); log_u(c->m); log_s(" TRext="); log_u(c->trext); log_s(" DR="); log_u(c->dr);
            log_s(" iv0="); log_u(g_iv[0] * 10u / CYC_US); log_s(" RTcal="); log_u(g_iv[1] * 10u / CYC_US);
            log_s(" TRcal="); log_u(g_iv[2] * 10u / CYC_US); log_s(" (x0.1us) tick_cyc="); log_u(g_arr + 1u);
            log_s(" fire_us="); log_u(fire_delay() / CYC_US);
            log_s(" rn_levels="); log_u(g_prep_nlev); log_s(" epc_levels="); log_u(g_epc_nlev); log_s("\r\n");
        }
    }
    if (g_state >= ST_ACKED && c->session == g_session){ inv_write(g_session, (uint8_t)!g_inv[g_session]); g_nflip++; }
    flags_refresh();
    g_session = c->session; g_q = c->q; g_awaiting = 0;
    g_round_trunc = g_trunc && (c->sel == 2u || c->sel == 3u);
    if (g_force){ send_rn16(ts, 'Q'); return 1; }
    /* Sel: 0/1 = all tags, 2 = only ~SL, 3 = only SL. Target must equal our inventoried flag. */
    if ((c->sel == 3u && !g_sl) || (c->sel == 2u && g_sl) || c->target != g_inv[g_session]){
        g_state = ST_READY; return 0;
    }
    if (new_slot()){ send_rn16(ts, 'Q'); return 1; }
    g_state = ST_ARBITRATE; return 0;
}
static uint8_t on_query(const gen2_cmd_t *c, uint32_t ts){
    uint8_t sent = on_query_inner(c, ts);
    if (g_verbose >= 2u){                               /* after any reply: nothing printed inside T1 */
        ev_lvl_begin(2); log_s("RX QUERY dr="); log_u(c->dr); log_s(" m="); log_u(c->m); log_s(" trext="); log_u(c->trext);
        log_s(" sel="); log_u(c->sel); log_s(" s="); log_u(c->session); log_s(c->target ? " t=B q=" : " t=A q="); log_u(c->q);
        log_s(sent ? " -> replied\r\n" : (g_state == ST_ARBITRATE) ? " -> waiting for slot\r\n" : " -> not taking part\r\n");
    }
    return sent;
}
static uint8_t on_queryrep_inner(const gen2_cmd_t *c, uint32_t ts){
    if (g_force || c->qa_session != g_session) return 0;
    g_awaiting = 0;
    if (g_state >= ST_ACKED){ flip_inventoried(); return 0; }
    if (g_state == ST_REPLY){ g_state = ST_ARBITRATE; g_slot = 0x7FFFu; return 0; }  /* nobody ACKed us */
    if (g_state == ST_ARBITRATE && --g_slot == 0){ send_rn16(ts, 'R'); return 1; }
    return 0;
}
static uint8_t on_queryrep(const gen2_cmd_t *c, uint32_t ts){
    uint8_t sent = on_queryrep_inner(c, ts);
    if (!sent && g_verbose >= 2u) g_co_rep++;
    return sent;
}
static uint8_t on_queryadjust_inner(const gen2_cmd_t *c, uint32_t ts){
    g_nqadj++;
    if (g_force || c->qa_session != g_session) return 0;
    g_awaiting = 0;
    if (g_state >= ST_ACKED){ flip_inventoried(); return 0; }
    if (g_state == ST_READY) return 0;
    if (c->updn == 6u && g_q < 15u) g_q++;              /* 110 = Q+1, 011 = Q-1, 000 = unchanged */
    else if (c->updn == 3u && g_q > 0u) g_q--;
    if (new_slot()){ send_rn16(ts, 'A'); return 1; }
    g_state = ST_ARBITRATE; return 0;
}
static uint8_t on_queryadjust(const gen2_cmd_t *c, uint32_t ts){
    uint8_t sent = on_queryadjust_inner(c, ts);
    if (!sent && g_verbose >= 2u){ g_co_adj++; g_co_updn = c->updn; }
    return sent;
}
/* Annex C note 5/6: between the two halves of an Access or a Kill, any recognised command other
 * than Req_RN or Query (and the matching second half) is improper - not executed, tag to
 * arbitrate. Returns 1 if `code` is improper now. */
static uint8_t improper(uint32_t code){
    uint8_t bad = (g_acc_step && code != 0xC1u && code != 0xC6u) || (g_kill_step && code != 0xC1u && code != 0xC4u);
    if (!bad) return 0;
    ev_begin(); log_s(g_acc_step ? "IMPROPER between Access halves: code=" : "IMPROPER between Kill halves: code=");
    log_h4(code); log_s(" -> arbitrate\r\n");
    g_acc_step = g_kill_step = 0; g_state = ST_ARBITRATE; g_awaiting = 0; g_nimproper++;
    return 1;
}
static uint8_t on_ack(const gen2_cmd_t *c, uint32_t ts){
    if (improper(0x01u)) return 0;                      /* an ACK inside a password sequence */
    uint8_t ours = g_force ? (g_awaiting && c->rn16 == g_sent_rn16)
                 : (g_state >= ST_OPEN) ? (c->rn16 == g_handle)
                 : ((g_state == ST_REPLY || g_state == ST_ACKED) && c->rn16 == g_sent_rn16);
    if (ours && g_epc_nlev){ send_epc(ts); return 1; }
    g_nack++;
    if (g_awaiting){                                    /* reader ACKed someone else in our slot */
        ev_begin(); log_s("ACK RN16="); log_h4(c->rn16); log_s(" (ours "); log_h4(g_sent_rn16); log_s(")\r\n");
    } else if (g_verbose >= 2u){
        ev_lvl_begin(2); log_s("RX ACK rn="); log_h4(c->rn16); log_s(" (not for us)\r\n");
    }
    g_awaiting = 0;
    if (g_state != ST_READY) g_state = ST_ARBITRATE;
    return 0;
}

/* ---------------- access commands (b = command bits incl. CRC-16) ---------------- */
static size_t frame_bits(uint32_t n, uint8_t *bits){
    uint32_t rtcal = rtcal_est();
    uint32_t skip = (g_iv[2] > g_iv[1]) ? 3u : 2u;
    return (n > skip) ? gen2_pie_classify(&g_iv[skip], n - skip, rtcal, bits) : 0;
}
/* payload bits + handle + CRC-16, sent as a dynamic reply */
static uint32_t reply_with_crc(uint8_t *rb, size_t rn, uint32_t ts, uint8_t ext){
    if (g_fa == FA_SILENT) return 0;
    if (g_fa == FA_ERROR){                              /* swap whatever was built for an error reply */
        rn = 0; put_bits(rb, &rn, 1, 1); put_bits(rb, &rn, g_fa_param & 0xFFu, 8); put_bits(rb, &rn, g_handle, 16);
    }
    put_bits(rb, &rn, (uint16_t)~crc16_bits(rb, rn), 16);
    if (g_fa == FA_BADCRC) rb[rn - 1u] ^= 1u;
    return send_dyn(rb, rn, ts, ext);
}
static uint32_t reply_error(uint8_t code, uint32_t ts, uint8_t ext){
    uint8_t rb[48]; size_t rn = 0;
    put_bits(rb, &rn, 1, 1); put_bits(rb, &rn, code, 8); put_bits(rb, &rn, g_handle, 16);
    return reply_with_crc(rb, rn, ts, ext);
}
/* Reserved words 4 and up (vendor words, e.g. the Monza 4QT's) are covered by no Gen2 lock field:
 * LK_NONE, never locked. */
#define LK_NONE 0xFFu
static uint8_t lock_field(uint8_t bank, uint32_t a){
    switch (bank){ case 0: return (a < 2u) ? LK_KILL : (a < 4u) ? LK_ACCESS : LK_NONE; case 1: return LK_EPC; case 2: return LK_TID; default: return LK_USER; }
}
/* May the reader touch this field in the current state? */
static uint8_t field_ok(uint8_t f){
    if (f == LK_NONE || !(g_lock[f] & 2u)) return 1;                    /* not password-locked */
    return !(g_lock[f] & 1u) && g_state == ST_SECURED;  /* locked: secured only; permalocked: never */
}
/* Req_RN: 11000001 | RN16 | CRC-16. From acknowledged it issues the access handle; in open
 * it issues a fresh RN16 (the reader XORs the next Write's data with it). */
static uint8_t on_req_rn(const uint8_t *b, uint32_t ts){
    uint16_t rn = (uint16_t)bv(b, 8, 16), out;
    if (g_state == ST_ACKED && rn == g_sent_rn16){
        out = g_handle = (uint16_t)(gen2_rn16(&g_tag) & (g_handle_msb0 ? 0x7FFFu : 0xFFFFu));
        /* zero access password = nothing to prove: straight to secured */
        g_state = (g_reserved[2] | g_reserved[3]) ? ST_OPEN : ST_SECURED;
        g_acc_step = g_kill_step = 0;
    }
    else if (g_state >= ST_OPEN && rn == g_handle){ out = g_cover = gen2_rn16(&g_tag); }
    else return 0;
    uint8_t rb[40]; size_t n = 0; put_bits(rb, &n, out, 16);
    uint32_t off = reply_with_crc(rb, n, ts, 0);
    g_nreqrn++;
    ev_begin(); log_s("REQ_RN -> "); log_h4(out); log_s(" off_us="); log_u(off); log_s("\r\n");
    return off != 0;
}
/* Read: 11000010 | MemBank(2) | WordPtr(EBV, 1 byte here) | WordCount(8) | handle | CRC-16.
 * Reply: 0 | words | handle | CRC-16, or 1 | error code | handle | CRC-16. */
static uint8_t on_read(const uint8_t *b, uint32_t ts){
    if (g_state < ST_OPEN || bv(b, 26, 16) != g_handle) return 0;
    uint8_t bank = (uint8_t)bv(b, 8, 2); uint32_t ptr = bv(b, 11, 7), cnt = bv(b, 18, 8);
    uint32_t len = bank_len(bank), off;
    if (cnt == 0 && ptr < len) cnt = len - ptr;         /* WordCount 0 = to the end of the bank */
    uint8_t locked = 0;                                 /* only the passwords can be read-locked */
    if (bank == 0) for (uint32_t i = 0; i < cnt; i++) if (!field_ok(lock_field(0, ptr + i))) locked = 1;
    uint8_t fits = reply_levels(1u + 16u * cnt + 32u, g_prep_m, g_prep_trext) + 1u <= DYNLV;
    if (g_nxp_rp) locked = 1;                           /* NXP ReadProtect: memory not readable */
    if (b[10] || cnt == 0 || cnt > READ_WORDS_MAX || ptr + cnt > len || !fits){
        off = reply_error(0x03, ts, 0);                 /* memory overrun (or more than we can send) */
    } else if (locked){
        off = reply_error(0x04, ts, 0);                 /* memory locked */
    } else {
        uint8_t *rb = g_rbits; size_t n = 0;
        put_bits(rb, &n, 0, 1);
        for (uint32_t i = 0; i < cnt; i++){
            uint16_t w = 0; bank_word(bank, ptr + i, &w);
            if (i == 0 && g_fa == FA_WRONGDATA) w ^= g_fa_param;
            put_bits(rb, &n, w, 16);
        }
        put_bits(rb, &n, g_handle, 16);
        off = reply_with_crc(rb, n, ts, 0);
    }
    g_nread++;
    ev_begin(); log_s("READ bank="); log_u(bank); log_s(" ptr="); log_u(ptr); log_s(" cnt="); log_u(cnt);
    log_s(" off_us="); log_u(off); log_s("\r\n");
    return off != 0;
}
/* Write: 11000011 | MemBank(2) | WordPtr(EBV) | Data(16, XOR last Req_RN value) | handle | CRC-16.
 * Reply (delayed form): 0 | handle | CRC-16, or the error form. */
static uint8_t on_write(const uint8_t *b, uint32_t ts){
    if (g_state < ST_OPEN || bv(b, 34, 16) != g_handle) return 0;
    uint8_t bank = (uint8_t)bv(b, 8, 2); uint32_t ptr = bv(b, 11, 7);
    uint16_t w = (uint16_t)(bv(b, 18, 16) ^ g_cover);
    uint16_t stored = (g_fa == FA_WRONGDATA) ? (uint16_t)(w ^ g_fa_param) : w;
    uint8_t err = b[10] ? 0x03u : !field_ok(lock_field(bank, ptr)) ? 0x04u
                : (g_fa == FA_NOSTORE) ? bank_check(bank, ptr) : bank_write(bank, ptr, stored);
    uint32_t off;
    if (err) off = reply_error(err, ts, 1);
    else { uint8_t rb[40]; size_t n = 0; put_bits(rb, &n, 0, 1); put_bits(rb, &n, g_handle, 16); off = reply_with_crc(rb, n, ts, 1); }
    g_nwrite++;
    ev_begin(); log_s("WRITE bank="); log_u(bank); log_s(" ptr="); log_u(ptr); log_s(" data="); log_h4(w);
    log_s(" err="); log_u(err); log_s(" off_us="); log_u(off); log_s("\r\n");
    return off != 0;
}

/* BlockWrite: 11000111 | MemBank(2) | WordPtr(EBV) | WordCount(8) | Data(16 x count, not
 * cover-coded) | handle | CRC-16.   BlockErase: 11001000 | MemBank | WordPtr | WordCount |
 * handle | CRC-16 (writes zeros). All words are checked first, so a refused block changes nothing.
 * Reply (delayed form): 0 | handle | CRC-16, or the error form. */
static uint8_t on_block(const uint8_t *b, uint32_t ts, uint8_t erase){
    uint32_t wc = bv(b, 18, 8);
    size_t rn_at = erase ? 26u : 26u + 16u * wc;
    if (g_state < ST_OPEN || bv(b, rn_at, 16) != g_handle) return 0;
    uint8_t bank = (uint8_t)bv(b, 8, 2); uint32_t ptr = bv(b, 11, 7);
    uint8_t err = (b[10] || wc == 0) ? 0x03u : 0u;
    for (uint32_t i = 0; !err && i < wc; i++){
        err = bank_check(bank, ptr + i);
        if (!err && !field_ok(lock_field(bank, ptr + i))) err = 0x04u;
    }
    for (uint32_t i = 0; !err && i < wc && g_fa != FA_NOSTORE; i++)
        err = bank_write(bank, ptr + i, erase ? 0u : (uint16_t)(bv(b, 26u + 16u * i, 16) ^ (g_fa == FA_WRONGDATA ? g_fa_param : 0u)));
    uint32_t off;
    if (err) off = reply_error(err, ts, 1);
    else { uint8_t rb[40]; size_t n = 0; put_bits(rb, &n, 0, 1); put_bits(rb, &n, g_handle, 16); off = reply_with_crc(rb, n, ts, 1); }
    g_nwrite++;
    ev_begin(); log_s(erase ? "BLOCKERASE bank=" : "BLOCKWRITE bank="); log_u(bank); log_s(" ptr="); log_u(ptr);
    log_s(" cnt="); log_u(wc);
    if (!erase){ log_s(" data="); for (uint32_t i = 0; i < wc && i < 9u; i++){ log_h4(bv(b, 26u + 16u * i, 16)); log_c(' '); } }
    log_s(" err="); log_u(err); log_s(" off_us="); log_u(off); log_s("\r\n");
    return off != 0;
}

/* Access: 11000110 | Password half (16, XOR last Req_RN value) | handle | CRC-16, sent twice
 * (upper half, then lower half), each preceded by its own Req_RN. Reply: handle | CRC-16.
 * A wrong password gets no reply to the second step and drops the tag back to arbitrate. */
static uint8_t on_access(const uint8_t *b, uint32_t ts){
    if (g_state < ST_OPEN || bv(b, 24, 16) != g_handle) return 0;
    uint16_t half = (uint16_t)(bv(b, 8, 16) ^ g_cover);
    if (sec_timeout_now()){
        g_acc_step = 0;
        uint32_t off = reply_error(0x08, ts, 0);
        ev_begin(); log_s("ACCESS refused: security timeout (half="); log_h4(half); log_s(")\r\n");
        return off != 0;
    }
    g_kill_step = 0; g_naccess++;
    uint32_t tried = ((uint32_t)g_pw_hi << 16) | half;     /* only meaningful on the second step */
    if (!g_acc_step){ g_acc_step = 1; g_pw_hi = half; }
    else {
        g_acc_step = 0;
        if (g_pw_hi != g_reserved[2] || half != g_reserved[3]){
            g_state = ST_ARBITRATE;
            sec_timeout_start();
            ev_begin(); log_s("ACCESS wrong password: reader tried "); log_h8(tried);
            log_s(" (tag has "); log_h4(g_reserved[2]); log_h4(g_reserved[3]); log_s(")\r\n");
            return 0;
        }
        g_state = ST_SECURED;
        if (g_trace_on_secured){ g_trace_on_secured = 0; scratch_taken(); g_trace_n = 0; }
    }
    uint8_t rb[40]; size_t n = 0; put_bits(rb, &n, g_handle, 16);
    uint32_t off = reply_with_crc(rb, n, ts, 0);
    ev_begin();
    if (g_acc_step){ log_s("ACCESS 1/2 upper half="); log_h4(half); }
    else { log_s("ACCESS ok -> secured, password "); log_h8(tried); }
    log_s(" off_us="); log_u(off); log_s("\r\n");
    return off != 0;
}
/* Kill: 11000100 | Password half (16, cover-coded) | RFU(3) | handle | CRC-16, sent twice like
 * Access. First reply: handle | CRC-16. Second: 0 | handle | CRC-16 (delayed form), then silence.
 * A zero kill password means the tag cannot be killed (error reply). */
static uint8_t on_kill(const uint8_t *b, uint32_t ts){
    if (g_state < ST_OPEN || bv(b, 27, 16) != g_handle) return 0;
    uint16_t half = (uint16_t)(bv(b, 8, 16) ^ g_cover);
    uint8_t rb[40]; size_t n = 0; uint32_t off;
    g_acc_step = 0; g_nkill++;
    if (sec_timeout_now()){
        g_kill_step = 0;
        off = reply_error(0x08, ts, 1);
        ev_begin(); log_s("KILL refused: security timeout (half="); log_h4(half); log_s(")\r\n");
        return off != 0;
    }
    if (!g_kill_step){
        g_kill_step = 1; g_pw_hi = half;
        put_bits(rb, &n, g_handle, 16); off = reply_with_crc(rb, n, ts, 0);
        ev_begin(); log_s("KILL 1/2 upper half="); log_h4(half); log_s(" off_us="); log_u(off); log_s("\r\n");
        return off != 0;
    }
    g_kill_step = 0;
    if (!(g_reserved[0] | g_reserved[1])){
        off = reply_error(0x00, ts, 1);
        ev_begin(); log_s("KILL refused: kill password is zero (reader sent "); log_h4(g_pw_hi); log_h4(half); log_s(")\r\n");
        return off != 0;
    }
    if (g_pw_hi != g_reserved[0] || half != g_reserved[1]){
        g_state = ST_ARBITRATE; sec_timeout_start();
        ev_begin(); log_s("KILL wrong password: reader tried "); log_h4(g_pw_hi); log_h4(half);
        log_s(" (tag has "); log_h4(g_reserved[0]); log_h4(g_reserved[1]); log_s(")\r\n");
        return 0;
    }
    put_bits(rb, &n, 0, 1); put_bits(rb, &n, g_handle, 16); off = reply_with_crc(rb, n, ts, 1);
    if (g_fa != FA_NOSTORE){ g_killed = 1; g_state = ST_READY; g_nv_dirty = 1; }
    ev_begin(); log_s("KILLED with password "); log_h4(g_pw_hi); log_h4(half);
    log_s(" (silent until un-killed from the console) off_us="); log_u(off); log_s("\r\n");
    return off != 0;
}
/* Lock: 11000101 | Mask(10) | Action(10) | handle | CRC-16, secured state only. Mask and Action
 * each hold a (pwd-lock, permalock) pair for kill pwd, access pwd, EPC, TID, User, in that order.
 * Reply (delayed form): 0 | handle | CRC-16, or the error form if a permalocked field would change. */
static uint8_t on_lock(const uint8_t *b, uint32_t ts){
    if (g_state != ST_SECURED || bv(b, 28, 16) != g_handle) return 0;
    uint32_t mask = bv(b, 8, 10), action = bv(b, 18, 10);
    uint8_t nl[5], err = 0;
    for (int f = 0; f < 5; f++){
        int sh = 8 - 2 * f;
        uint8_t m = (uint8_t)((mask >> sh) & 3u), a = (uint8_t)((action >> sh) & 3u);
        nl[f] = (uint8_t)((g_lock[f] & ~m) | (a & m));
        if ((g_lock[f] & 1u) && nl[f] != g_lock[f]) err = 0x04;      /* permalocked: frozen */
    }
    uint32_t off;
    if (err) off = reply_error(err, ts, 1);
    else {
        if (g_fa != FA_NOSTORE){ for (int f = 0; f < 5; f++) g_lock[f] = nl[f]; g_nv_dirty = 1; }
        uint8_t rb[40]; size_t n = 0; put_bits(rb, &n, 0, 1); put_bits(rb, &n, g_handle, 16);
        off = reply_with_crc(rb, n, ts, 1);
    }
    g_nlock++;
    ev_begin(); log_s("LOCK mask="); log_h4(mask); log_s(" action="); log_h4(action); log_s(" err="); log_u(err);
    log_s(" -> kill/acc/epc/tid/user=");
    for (int f = 0; f < 5; f++) log_c((char)('0' + g_lock[f]));
    log_s(" off_us="); log_u(off); log_s("\r\n");
    return off != 0;
}

/* Select log lines wait in this queue for quiet air (sel_log_flush) */
typedef struct { uint32_t ms, ptr; uint16_t trunc_bit; uint8_t target, action, bank, len, match, trunc; char hex[64]; } sel_rec_t;
#define SELQ 8u
static sel_rec_t g_selq[SELQ];
static uint8_t g_sel_h = 0, g_sel_n = 0;
static uint32_t g_sel_drop = 0;
static uint32_t g_dlog_max = 0;          /* longest deferred log line, cycles (STAT dlog_us) */
static uint32_t g_fd_max = 0;            /* longest frame_done() at a delimiter, in cycles (STAT fdmax_us) */
static uint32_t g_sel_t[4], g_sel_seg[4]; /* timing probe: TIM2 at bits / CRC / match / end; worst real Select (STAT sel_us) */
/* Select: 1010 | Target(3) | Action(3) | MemBank(2) | Pointer(EBV) | Length(8) | Mask | Truncate | CRC-16.
 * No reply. Sets or clears SL / an inventoried flag depending on whether the mask matches. */
static void select_finish(const uint8_t *b, size_t p, uint8_t target, uint8_t action, uint8_t bank,
                          uint32_t ptr, uint32_t len, int match_pre);
static void on_select(const uint8_t *b, size_t nb){
    if (nb < 4u + 3u + 3u + 2u + 8u + 8u + 1u + 16u) return;
    uint8_t target = (uint8_t)bv(b, 4, 3), action = (uint8_t)bv(b, 7, 3), bank = (uint8_t)bv(b, 10, 2);
    size_t p = 12; uint32_t ptr = 0; uint8_t ext;
    do { if (p + 8u > nb) return; ext = b[p]; ptr = (ptr << 7) | bv(b, p + 1u, 7); p += 8u; } while (ext);
    if (p + 8u > nb) return;
    uint32_t len = bv(b, p, 8); p += 8u;
    if (p + len + 1u + 16u != nb || crc16_bits(b, nb) != 0x1D0Fu){ g_nbadcrc++; return; }
    g_sel_t[1] = TIM2->CNT;
    select_finish(b, p, target, action, bank, ptr, len, -1);
}

/* Incremental Select decode. A Select has no fixed length, so it is only acted on at the next
 * frame's delimiter - and decoding it there (bits, CRC-16, mask compare: up to 42 us for an
 * 80-bit mask) made the tag lose the first edges of a command that follows quickly: the
 * LJYZN-105 sends its Query ~90 us after a Select at Tari 6.25 us, with edges 16 and 33 us after
 * the delimiter. So rx_edge feeds every data interval of a frame that may be a Select through
 * sel_bit() as it arrives (a compare, a CRC step, the header parse, one mask bit; a memory word
 * fetch every 16 mask bits), and frame_done() only checks the length and the CRC residue and
 * applies the action. Frames this cannot follow fall back to on_select() above. */
static struct {
    uint8_t  on, stage, ext, target, action, bank, match;
    uint32_t pivot, nb, p, ptr, len, wa;
    uint16_t crc, w;
} rs;
static uint8_t rs_bits[MAXSYM];
static uint32_t g_nsel_fast = 0;          /* Selects handled by sel_fast() (self-test check) */
enum { RS_HDR, RS_EBV, RS_LEN, RS_MASK, RS_TAIL };
static void sel_start(uint32_t pivot){
    rs.on = 1; rs.stage = RS_HDR; rs.pivot = pivot; rs.nb = 0; rs.crc = 0xFFFFu; rs.ptr = 0; rs.p = 12;
}
static inline void sel_bit(uint32_t iv){
    uint32_t j = rs.nb;
    if (j >= MAXSYM){ rs.on = 0; return; }
    uint8_t bit = (iv > rs.pivot) ? 1u : 0u;
    rs_bits[j] = bit; rs.nb = j + 1u;
    { uint16_t x = (uint16_t)(((rs.crc >> 15) ^ bit) & 1u); rs.crc = (uint16_t)(rs.crc << 1); if (x) rs.crc ^= 0x1021u; }
    switch (rs.stage){
    case RS_HDR:
        if (j == 3u && bv(rs_bits, 0, 4) != 0xAu){ rs.on = 0; return; }
        if (j == 11u){
            rs.target = (uint8_t)bv(rs_bits, 4, 3); rs.action = (uint8_t)bv(rs_bits, 7, 3); rs.bank = (uint8_t)bv(rs_bits, 10, 2);
            rs.stage = RS_EBV;
        }
        break;
    case RS_EBV:
        if (j == rs.p + 7u){
            rs.ext = rs_bits[rs.p]; rs.ptr = (rs.ptr << 7) | bv(rs_bits, rs.p + 1u, 7); rs.p += 8u;
            if (!rs.ext) rs.stage = RS_LEN;
            else if (rs.p > 12u + 8u * 4u){ rs.on = 0; return; }   /* EBV longer than a 28-bit pointer */
        }
        break;
    case RS_LEN:
        if (j == rs.p + 7u){
            rs.len = bv(rs_bits, rs.p, 8); rs.p += 8u;
            rs.match = (rs.bank != 0); rs.wa = 0xFFFFFFFFu;
            rs.stage = rs.len ? RS_MASK : RS_TAIL;
        }
        break;
    case RS_MASK: {
        if (rs.match){
            uint32_t a = rs.ptr + (j - rs.p);
            if ((a >> 4) != rs.wa){ rs.wa = a >> 4; if (!bank_word(rs.bank, rs.wa, &rs.w)) rs.match = 0; }
            if (rs.match && ((rs.w >> (15u - (a & 15u))) & 1u) != bit) rs.match = 0;
        }
        if (j + 1u == rs.p + rs.len) rs.stage = RS_TAIL;
        break; }
    default: break;                                     /* Truncate bit and CRC-16: only counted */
    }
}
/* frame_done(): the frame's n intervals were all followed by sel_bit(). 1 = handled. */
static uint8_t sel_fast(uint32_t n){
    if (!rs.on || rs.stage != RS_TAIL || rs.nb + 2u != n) return 0;
    if (rs.p + rs.len + 1u + 16u != rs.nb || rs.crc != 0x1D0Fu){ g_nbadcrc++; return 1; }
    g_sel_t[1] = TIM2->CNT; g_nsel_fast++;
    select_finish(rs_bits, rs.p, rs.target, rs.action, rs.bank, rs.ptr, rs.len, rs.match);
    return 1;
}
static void select_finish(const uint8_t *b, size_t p, uint8_t target, uint8_t action, uint8_t bank,
                          uint32_t ptr, uint32_t len, int match_pre){
    /* Truncate (6.3.2.12.1.1): only with Target = SL and MemBank = EPC, else the whole Select is
     * ignored; a Truncate mask must end inside the EPC, else not-matching. The most recent valid
     * Select decides whether replies are truncated. */
    uint8_t trunc = b[p + len];
    if (trunc && (target != 4u || bank != 1u)){
        ev_begin(); log_s("SELECT ignored: Truncate needs Target=SL and MemBank=EPC (tgt="); log_u(target);
        log_s(" bank="); log_u(bank); log_s(")\r\n");
        return;
    }
    uint8_t match = (match_pre >= 0) ? (uint8_t)match_pre : (bank != 0);   /* bank 00 is not selectable here */
    /* one memory word per 16 mask bits: fetching the word for every bit took 41 us for an 80-bit
     * mask, and this runs while the next command's first symbols are arriving */
    uint16_t w = 0; uint32_t wa = 0xFFFFFFFFu;
    for (uint32_t i = 0; match_pre < 0 && match && i < len; i++){
        uint32_t bit = ptr + i;
        if ((bit >> 4) != wa){ wa = bit >> 4; if (!bank_word(bank, wa, &w)){ match = 0; break; } }
        if (((w >> (15u - (bit & 15u))) & 1u) != b[p + i]) match = 0;
    }
    /* Action table: what to do when matching / not matching.
     *   A = assert SL or set inventoried A, D = deassert SL or set B, N = negate, - = nothing */
    static const char on_match[8] = { 'A', 'A', '-', 'N', 'D', 'D', '-', '-' };
    static const char on_miss[8]  = { 'D', '-', 'D', '-', 'A', '-', 'A', 'N' };
    uint32_t epc_end = 0x20u + 8u * g_cfg.epc_len, mend = ptr + len;
    if (trunc && (mend <= 0x20u || mend > epc_end)) match = 0;
    g_trunc = trunc; g_trunc_bit = (uint16_t)(trunc ? mend - 0x20u : 0u);
    g_sel_t[2] = TIM2->CNT;
    char act = match ? on_match[action] : on_miss[action];
    flags_refresh();
    if (target <= 4u && act != '-'){
        uint8_t cur = (target == 4u) ? g_sl : g_inv[target];
        /* SL: asserted = 1. Inventoried: A = 0, B = 1 - so "assert/A" stores opposite values. */
        uint8_t a_val = (target == 4u) ? 1u : 0u;
        uint8_t nv = (act == 'A') ? a_val : (act == 'D') ? (uint8_t)!a_val : (uint8_t)!cur;
        if (target == 4u) g_sl = nv; else inv_write(target, nv);
    }
    g_state = ST_READY; g_awaiting = 0; g_nselect++;
    /* This runs at the next frame's delimiter (a Select has no fixed length), so the log line is
     * only queued here: printing it at once made the tag miss the start of the following Query. */
    if (g_selftest) return;
    if (g_sel_n >= SELQ){ g_sel_drop++; return; }
    sel_rec_t *r = &g_selq[(g_sel_h + g_sel_n++) % SELQ];
    clock_update();
    r->ms = g_ms; r->target = target; r->action = action; r->bank = bank; r->ptr = ptr; r->len = (uint8_t)len;
    r->match = match; r->trunc = trunc; r->trunc_bit = g_trunc_bit;
    for (uint32_t i = 0; i < len; i += 4){
        uint32_t v = 0; for (uint32_t j = 0; j < 4; j++) v = (v << 1) | ((i + j < len) ? b[p + i + j] : 0u);
        r->hex[i >> 2] = "0123456789ABCDEF"[v];
    }
}
/* Print the queued Select lines with the time they arrived; only while the air is quiet. */
static uint8_t sel_log_flush(void){
    if (g_sel_n){
        const sel_rec_t *r = &g_selq[g_sel_h];
        g_stamp_ms = r->ms ? r->ms : 1u;
        ev_begin(); log_s("SELECT tgt="); log_u(r->target); log_s(" act="); log_u(r->action); log_s(" bank="); log_u(r->bank);
        log_s(" ptr="); log_u(r->ptr); log_s(" len="); log_u(r->len); log_s(" mask=");
        for (uint32_t i = 0; i < r->len; i += 4) log_c(r->hex[i >> 2]);
        log_s(r->match ? " match" : " miss"); if (r->trunc){ log_s(" truncate from EPC bit "); log_u(r->trunc_bit); }
        log_s("\r\n");
        g_sel_h = (uint8_t)((g_sel_h + 1u) % SELQ); g_sel_n--;
        return 1;
    }
    if (g_sel_drop){ ev_begin(); log_s("SELECT log: "); log_u(g_sel_drop); log_s(" lines lost (queue full)\r\n"); g_sel_drop = 0; return 1; }
    return 0;
}

/* CRC-5 (x^5 + x^3 + 1, preset 01001) over a Query's 22 bits leaves 00000 when intact. A Query
 * with a CRC-5 error is invalid and ignored (6.3.2.12.2.1). */
static uint8_t crc5_ok(const uint8_t *b, size_t n){
    uint8_t c = 0x09;
    for (size_t i = 0; i < n; i++){
        uint8_t x = (uint8_t)(((c >> 4) ^ b[i]) & 1u);
        c = (uint8_t)((c << 1) & 0x1Fu); if (x) c ^= 0x09u;
    }
    return c == 0;
}
/* A frame that ended without matching one of the counted commands: Select is handled here
 * (it needs no reply, so it can wait for the frame to end); anything else is logged. */
volatile uint32_t g_nrunt = 0;           /* frames too short to be any command (edge noise) */
typedef struct { uint32_t ms; uint16_t n, nb; uint8_t type, crc_ok; char hex[(MAXSYM + 3u) / 4u]; } unk_rec_t;
#define UNKQ 4u
static unk_rec_t g_unkq[UNKQ];
static uint8_t g_unk_h = 0, g_unk_n = 0;
static uint32_t g_unk_drop = 0;
static void frame_done(uint32_t n){
    static uint8_t bits[MAXSYM];
    if (n < 6u){ g_nrunt++; return; }                   /* QueryRep (6) is the shortest command */
    uint32_t t0 = TIM2->CNT;
    g_sel_t[0] = t0; g_sel_t[1] = g_sel_t[2] = 0;
    if (sel_fast(n)){                                   /* a Select decoded while it arrived */
        rs.on = 0;
        uint32_t t4 = TIM2->CNT;
        if (!g_selftest && g_sel_t[2] && t4 - t0 > g_sel_seg[3]){
            g_sel_seg[0] = 0; g_sel_seg[1] = g_sel_t[1] - t0; g_sel_seg[2] = g_sel_t[2] - g_sel_t[1]; g_sel_seg[3] = t4 - t0;
        }
        return;
    }
    rs.on = 0;
    size_t nb = frame_bits(n, bits);
    if (nb >= 4u && bv(bits, 0, 4) == 0xAu && g_iv[2] <= g_iv[1]){
        g_sel_t[0] = TIM2->CNT; g_sel_t[1] = g_sel_t[2] = 0;
        on_select(bits, nb);
        uint32_t t4 = TIM2->CNT;
        if (!g_selftest && g_sel_t[2] && t4 - t0 > g_sel_seg[3]){
            g_sel_seg[0] = g_sel_t[0] - t0; g_sel_seg[1] = g_sel_t[1] - g_sel_t[0];
            g_sel_seg[2] = g_sel_t[2] - g_sel_t[1]; g_sel_seg[3] = t4 - t0;
        }
        return;
    }
    gen2_cmd_t c; gen2_parse_cmd(bits, nb, &c);
    if (++g_badframes >= 6u){ g_badframes = 0; g_gap_min = 118u * CYC_US; }
    /* Unrecognised frame: every bit (hex, left-aligned) and whether a trailing CRC-16 checks, so
     * an unknown or vendor command can be identified from the log alone. Only queued here - this
     * runs at the next frame's delimiter, and printing it cost that frame its first edges. */
    if (g_selftest) return;
    if (g_sniff && !(nb >= 24u && crc16_bits(bits, nb) == 0x1D0Fu)) return;   /* sniffing: only frames that check */
    if (g_unk_n >= UNKQ){ g_unk_drop++; return; }
    unk_rec_t *r = &g_unkq[(g_unk_h + g_unk_n++) % UNKQ];
    clock_update();
    r->ms = g_ms; r->n = (uint16_t)n; r->nb = (uint16_t)nb; r->type = (uint8_t)c.type;
    r->crc_ok = (uint8_t)(nb >= 24u && crc16_bits(bits, nb) == 0x1D0Fu);
    size_t nh = (nb + 3u) / 4u; if (nh > sizeof r->hex) nh = sizeof r->hex;
    for (size_t k = 0; k < nh; k++){
        uint32_t v = 0, i = 4u * k; for (size_t j = 0; j < 4; j++) v = (v << 1) | ((i + j < nb) ? bits[i + j] : 0u);
        r->hex[k] = "0123456789ABCDEF"[v];
    }
}
static uint8_t unk_log_flush(void){
    if (g_unk_n){
        const unk_rec_t *r = &g_unkq[g_unk_h];
        g_stamp_ms = r->ms ? r->ms : 1u;
        ev_begin();
        log_s("? "); log_s(cmd_name((gen2_cmd_type_t)r->type)); log_s(" n="); log_u(r->n); log_s(" bits="); log_u(r->nb); log_s(" hex=");
        size_t nh = (r->nb + 3u) / 4u; if (nh > sizeof r->hex) nh = sizeof r->hex;
        for (size_t k = 0; k < nh; k++) log_c(r->hex[k]);
        log_s(r->crc_ok ? " crc16=ok" : " crc16=no"); log_s("\r\n");
        g_unk_h = (uint8_t)((g_unk_h + 1u) % UNKQ); g_unk_n--;
        return 1;
    }
    if (g_unk_drop){ ev_begin(); log_s("? log: "); log_u(g_unk_drop); log_s(" unrecognised frames not shown (queue full)\r\n"); g_unk_drop = 0; return 1; }
    return 0;
}
/* Back to the factory tag: default EPC, zero passwords, empty user memory, nothing locked,
 * not killed. This is the "un-brick" - nothing a reader does survives it. */
static void log_stats(void);

/* ---------------- non-volatile tag image ----------------
 * Records in the last two flash pages (62-63, 0x0801F000; pages 0-3 hold the bootloader and 4-61
 * the firmware, fwimg.h).
 * Rewritten only when something changed, and only while the reader's carrier is off: erasing a
 * page stalls the CPU for ~25 ms. J-Link reflashing leaves this page alone, so the image also
 * survives firmware updates - the magic/version/CRC decide whether it is still usable. */
/* The image is appended as records to flash pages 62 and 63 (0x0801F000 / 0x0801F800, 2 KB each,
 * 8 records per page); the valid record with the highest sequence number wins. A save only
 * programs 64-bit words - ~0.1 ms of stall each, checking between them that no reader has started
 * (an interrupted record fails its CRC and is skipped). A page is erased (~22 ms stall) only once
 * it is needed and the carrier has been gone for over a second. Spreads wear over both pages. */
#define NV_PAGE0  62u
#define NV_BASE(pg) (0x08000000u + 2048u * (NV_PAGE0 + (pg)))
#define NV_SLOTS  8u
#define NV_MAGIC  0x35475455u            /* "UTG5": Reserved bank up to RES_WORDS_MAX words */
#define NV_WORDS 64u                     /* 256 bytes, a whole number of 64-bit flash words; 8 per page */
typedef union {
    struct {
        uint32_t magic, seq;
        uint16_t pc; uint8_t epc_len, killed;
        uint8_t  epc[2 * EPC_WORDS_MAX];
        uint16_t reserved[RES_WORDS_MAX], tid[TID_WORDS_MAX], user[USER_WORDS_MAX];
        uint8_t  lock[5], handle_msb0, tid_len, user_len;
        uint16_t nxp_cfg, qt; uint8_t nxp_psf, nxp_rp;
        uint16_t thr, thr_pk;            /* comparator threshold and the carrier it was set for */
        uint16_t floor;                  /* carrier floor set with "g N"; 0 = the board default */
        uint8_t  res_len, epc_mem, spare[6];   /* Reserved words offered; EPC memory words (0 = PC length); spare = 0 */
        uint16_t crc;                    /* gen2_crc16 over everything before it */
    } f;
    uint32_t w[NV_WORDS];
} nv_t;
typedef char nv_fits[(sizeof(nv_t) == 4u * NV_WORDS && NV_SLOTS * sizeof(nv_t) <= 2048u) ? 1 : -1];
#define NV_CRC_AT ((size_t)&((nv_t *)0)->f.crc)   /* bytes covered by the CRC */
_Static_assert(offsetof(nv_t, f.crc) + 2u == sizeof(nv_t), "the CRC must be the last field of nv_t");
/* The layout before (firmware up to d441288, "UTG4", 232 bytes, Reserved = 4 words), read only: an
 * image in it is loaded and the next save writes the current layout after it (see nv4_load). Its
 * records written before the floor was stored have their CRC where the floor is now, over the
 * bytes before it. */
#define NV4_MAGIC 0x34475455u
#define NV4_WORDS 58u
typedef union {
    struct {
        uint32_t magic, seq;
        uint16_t pc; uint8_t epc_len, killed;
        uint8_t  epc[2 * EPC_WORDS_MAX];
        uint16_t reserved[4], tid[TID_WORDS_MAX], user[USER_WORDS_MAX];
        uint8_t  lock[5], handle_msb0, tid_len, user_len;
        uint16_t nxp_cfg, qt; uint8_t nxp_psf, nxp_rp;
        uint16_t thr, thr_pk;
        uint16_t floor;
        uint16_t crc;
    } f;
    uint32_t w[NV4_WORDS];
} nv4_t;
typedef char nv4_size[(sizeof(nv4_t) == 4u * NV4_WORDS) ? 1 : -1];
#define NV4_CRC_AT ((size_t)&((nv4_t *)0)->f.crc)
#define NV4_CRC_AT_OLD ((size_t)&((nv4_t *)0)->f.floor)
volatile uint32_t g_nvsaves = 0, g_nverr = 0, g_novf = 0, g_nvaborts = 0, g_nverase = 0;
static uint32_t g_nv_pg = 0, g_nv_slot = 0, g_nv_seq = 0;   /* page / next free slot being appended */
static const nv_t *nv_at(uint32_t pg, uint32_t slot){ return (const nv_t *)(NV_BASE(pg) + slot * sizeof(nv_t)); }
static uint8_t nv_blank(const uint32_t *w, uint32_t n){
    for (uint32_t i = 0; i < n; i++) if (w[i] != 0xFFFFFFFFu) return 0;
    return 1;
}
static const nv4_t *nv4_at(uint32_t pg, uint32_t slot){ return (const nv4_t *)(NV_BASE(pg) + slot * sizeof(nv4_t)); }
static uint8_t nv4_old(const nv4_t *v){             /* valid in the UTG4 layout without the floor */
    return v->f.floor == gen2_crc16((const uint8_t *)v, NV4_CRC_AT_OLD) && v->f.crc == 0u;
}
static uint8_t nv4_valid(const nv4_t *v){
    return v->f.magic == NV4_MAGIC && (v->f.crc == gen2_crc16((const uint8_t *)v, NV4_CRC_AT) || nv4_old(v))
        && v->f.epc_len <= 2u * EPC_WORDS_MAX && v->f.tid_len <= TID_WORDS_MAX && v->f.user_len <= USER_WORDS_MAX;
}
static uint8_t nv_valid(const nv_t *v){
    return v->f.magic == NV_MAGIC && v->f.crc == gen2_crc16((const uint8_t *)v, NV_CRC_AT)
        && v->f.epc_len <= 2u * EPC_WORDS_MAX && v->f.tid_len <= TID_WORDS_MAX && v->f.user_len <= USER_WORDS_MAX
        && v->f.res_len >= 4u && v->f.res_len <= RES_WORDS_MAX;
}
/* First never-written slot of a page (NV_SLOTS = full). */
static uint32_t nv_first_free(uint32_t pg){
    for (uint32_t i = 0; i < NV_SLOTS; i++) if (nv_blank(nv_at(pg, i)->w, NV_WORDS)) return i;
    return NV_SLOTS;
}

static void nv_pack(nv_t *v){
    for (uint32_t i = 0; i < NV_WORDS; i++) v->w[i] = 0;
    v->f.magic = NV_MAGIC; v->f.seq = g_nv_seq + 1u; v->f.pc = g_cfg.pc; v->f.epc_len = g_cfg.epc_len; v->f.killed = g_killed;
    for (uint32_t i = 0; i < 2u * EPC_WORDS_MAX; i++) v->f.epc[i] = g_cfg.epc[i];
    for (uint32_t i = 0; i < RES_WORDS_MAX; i++) v->f.reserved[i] = g_reserved[i];
    v->f.res_len = g_res_len; v->f.epc_mem = g_epc_mem;
    for (uint32_t i = 0; i < TID_WORDS_MAX; i++) v->f.tid[i] = g_tid[i];
    for (uint32_t i = 0; i < USER_WORDS_MAX; i++) v->f.user[i] = g_user[i];
    for (int i = 0; i < 5; i++) v->f.lock[i] = g_lock[i];
    v->f.handle_msb0 = g_handle_msb0; v->f.tid_len = g_tid_len; v->f.user_len = g_user_len;
    v->f.nxp_cfg = g_nxp_cfg; v->f.qt = g_qt; v->f.nxp_psf = g_nxp_psf; v->f.nxp_rp = g_nxp_rp;
    if (g_thr_ok){ v->f.thr = g_thr; v->f.thr_pk = g_thr_pk; }
    v->f.floor = (g_floor != BOARD_FLOOR) ? (uint16_t)g_floor : 0u;   /* default: follows the firmware */
    v->f.crc = gen2_crc16((const uint8_t *)v, NV_CRC_AT);
}
static void tag_power_reset(void);
static void tag_factory_reset(void){
    g_cfg = g_cfg_default;
    for (uint32_t i = 0; i < RES_WORDS_MAX; i++) g_reserved[i] = 0;
    g_res_len = 4; g_epc_mem = 0;
    for (uint32_t i = 0; i < TID_WORDS_MAX; i++) g_tid[i] = (i < 4u) ? g_tid_default[i] : 0u;
    for (uint32_t i = 0; i < USER_WORDS_MAX; i++) g_user[i] = 0;
    g_tid_len = 4; g_user_len = 8;
    for (int i = 0; i < 5; i++) g_lock[i] = 0;
    g_nxp_cfg = 0; g_qt = 0; g_nxp_psf = 0; g_nxp_rp = 0; g_qt_vol_valid = 0;
    g_killed = 0; g_epc_dirty = 1; g_nv_dirty = 1;
    fault_clear();
    /* behaviour back to default, every flag back to A / ~SL, no security timeout running */
    g_force = 0; g_handle_msb0 = 0; g_persist = 1; g_s1_ms = 2000; g_s23_ms = 3000; g_sectimeout_ms = 0;
    g_sec_active = 0; g_power_check = 0; g_verbose = 1;
    g_inv[0] = g_inv[1] = g_inv[2] = g_inv[3] = 0; g_sl = 0;
    pc_fix();
    tag_power_reset();
}
/* No record in the current layout: load the newest UTG4 record (Reserved = 4 words) if there is one.
 * It stays where it is; the image is marked unsaved, and the next save appends a record in the
 * current layout in the same page after the old records (nv_first_free checks whole 256-byte
 * slots), so nothing is erased here and the spare-page erase still only touches the other page.
 * With nothing usable at all: the factory tag. */
static uint8_t nv4_load(void){
    const nv4_t *v = 0;
    for (uint32_t pg = 0; pg < 2u; pg++)
        for (uint32_t i = 0; sizeof(nv4_t) * (i + 1u) <= 2048u; i++){
            const nv4_t *c = nv4_at(pg, i);
            if (nv4_valid(c) && (!v || c->f.seq > v->f.seq)){ v = c; g_nv_pg = pg; }
        }
    if (!v){                                            /* nothing usable: append to a page with room */
        g_nv_pg = (nv_first_free(0) < NV_SLOTS) ? 0u : 1u;
        g_nv_slot = nv_first_free(g_nv_pg); g_nv_seq = 0;
        tag_factory_reset(); return 0;
    }
    g_nv_seq = v->f.seq; g_nv_slot = nv_first_free(g_nv_pg);
    g_cfg = g_cfg_default;
    g_cfg.pc = v->f.pc; g_cfg.epc_len = v->f.epc_len; g_killed = v->f.killed;
    for (uint32_t i = 0; i < 2u * EPC_WORDS_MAX; i++) g_cfg.epc[i] = v->f.epc[i];
    for (uint32_t i = 0; i < RES_WORDS_MAX; i++) g_reserved[i] = (i < 4u) ? v->f.reserved[i] : 0u;
    g_res_len = 4; g_epc_mem = 0;
    for (uint32_t i = 0; i < TID_WORDS_MAX; i++) g_tid[i] = v->f.tid[i];
    for (uint32_t i = 0; i < USER_WORDS_MAX; i++) g_user[i] = v->f.user[i];
    g_tid_len = v->f.tid_len; g_user_len = v->f.user_len;
    g_nxp_cfg = v->f.nxp_cfg; g_qt = v->f.qt; g_nxp_psf = v->f.nxp_psf & 1u; g_nxp_rp = v->f.nxp_rp & 1u;
    for (int i = 0; i < 5; i++) g_lock[i] = v->f.lock[i] & 3u;
    g_handle_msb0 = v->f.handle_msb0 & 1u;
    if (v->f.thr_pk){ g_thr = v->f.thr; g_thr_pk = g_thr_saved_pk = v->f.thr_pk; g_thr_ok = 1; }
    if (!nv4_old(v) && v->f.floor >= FLOOR_MIN && v->f.floor <= FLOOR_MAX) g_floor = v->f.floor;
    g_epc_dirty = 1; g_nv_dirty = 1;                    /* written again in the current layout */
    pc_fix();
    tag_power_reset();
    return 1;
}
/* Load the newest valid record; fall back to an older layout, then to the factory tag. Also finds
 * where the next record goes. */
static uint8_t nv_load(void){
    const nv_t *v = 0;
    for (uint32_t pg = 0; pg < 2u; pg++)
        for (uint32_t i = 0; i < NV_SLOTS; i++){
            const nv_t *c = nv_at(pg, i);
            if (nv_valid(c) && (!v || c->f.seq > v->f.seq)){ v = c; g_nv_pg = pg; }
        }
    if (!v) return nv4_load();                          /* none in this layout: an older image, or nothing */
    g_nv_seq = v->f.seq; g_nv_slot = nv_first_free(g_nv_pg);
    g_cfg = g_cfg_default;
    g_cfg.pc = v->f.pc; g_cfg.epc_len = v->f.epc_len; g_killed = v->f.killed;
    for (uint32_t i = 0; i < 2u * EPC_WORDS_MAX; i++) g_cfg.epc[i] = v->f.epc[i];
    for (uint32_t i = 0; i < RES_WORDS_MAX; i++) g_reserved[i] = v->f.reserved[i];
    g_res_len = v->f.res_len; g_epc_mem = (v->f.epc_mem <= EPC_WORDS_MAX) ? v->f.epc_mem : 0u;
    for (uint32_t i = 0; i < TID_WORDS_MAX; i++) g_tid[i] = v->f.tid[i];
    for (uint32_t i = 0; i < USER_WORDS_MAX; i++) g_user[i] = v->f.user[i];
    g_tid_len = v->f.tid_len; g_user_len = v->f.user_len;
    g_nxp_cfg = v->f.nxp_cfg; g_qt = v->f.qt; g_nxp_psf = v->f.nxp_psf & 1u; g_nxp_rp = v->f.nxp_rp & 1u;
    for (int i = 0; i < 5; i++) g_lock[i] = v->f.lock[i] & 3u;
    g_handle_msb0 = v->f.handle_msb0 & 1u;
    if (v->f.thr_pk){ g_thr = v->f.thr; g_thr_pk = g_thr_saved_pk = v->f.thr_pk; g_thr_ok = 1; }
    if (v->f.floor >= FLOOR_MIN && v->f.floor <= FLOOR_MAX) g_floor = v->f.floor;
    g_epc_dirty = 1; g_nv_dirty = 0;
    pc_fix();
    tag_power_reset();
    return 1;
}
static void flash_wait(void){ while (FLASH->SR & FLASH_SR_BSY) { } }
/* Write the image if it differs from flash. Blocks ~25 ms: call only with the carrier off. */
static void nv_unlock(void){ flash_wait(); FLASH->KEYR = 0x45670123u; FLASH->KEYR = 0xCDEF89ABu; FLASH->SR = FLASH->SR; }
static void nv_lock(void){ FLASH->CR = 0; FLASH->CR = FLASH_CR_LOCK; }
/* Append the image if it changed. Gives up (image stays unsaved) if a reader starts talking. */
static void nv_save(void){
    nv_t v; nv_pack(&v);
    const nv_t *cur = 0;
    for (uint32_t pg = 0; pg < 2u && !cur; pg++)        /* the record now in force */
        for (uint32_t i = 0; i < NV_SLOTS; i++){
            const nv_t *c = nv_at(pg, i);
            if (nv_valid(c) && c->f.seq == g_nv_seq){ cur = c; break; }
        }
    if (cur){                                           /* unchanged apart from the sequence number? */
        uint8_t same = 1;
        const uint8_t *a = (const uint8_t *)cur, *b = (const uint8_t *)&v;
        for (size_t i = 8; i < NV_CRC_AT && same; i++) if (a[i] != b[i]) same = 0;
        if (same){ g_nv_dirty = 0; return; }
    }
    if (g_nv_slot >= NV_SLOTS){                         /* page full: continue on the other one, if erased */
        uint32_t other = g_nv_pg ^ 1u;
        if (!nv_blank((const uint32_t *)NV_BASE(other), 512u)) return;   /* wait for nv_erase_spare() */
        g_nv_pg = other; g_nv_slot = 0;
    }
    uint32_t addr = NV_BASE(g_nv_pg) + g_nv_slot * sizeof(nv_t);
    g_nv_slot++;                                        /* used from now on, even if interrupted */
    nv_unlock();
    FLASH->CR = FLASH_CR_PG;
    uint8_t aborted = 0;
    for (uint32_t i = 0; i < NV_WORDS; i += 2){         /* 64-bit words, ~85 us each */
        if ((TIM2->SR & TIM_SR_CC1IF_Msk) || (COMP1->CSR & COMP_CSR_VALUE)){ aborted = 1; break; }
        *(volatile uint32_t *)(addr + 4u * i)      = v.w[i];
        *(volatile uint32_t *)(addr + 4u * i + 4u) = v.w[i + 1];
        flash_wait();
    }
    nv_lock();
    slow_done("flash save");
    if (aborted){ g_nvaborts++; ev_begin(); log_s("NV save interrupted by a reader - will retry\r\n"); return; }
    if (!nv_valid((const nv_t *)addr)){ g_nverr++; ev_begin(); log_s("NV save FAILED\r\n"); return; }
    g_nv_seq = v.f.seq; g_nv_dirty = 0; g_nvsaves++;
    if (g_thr_ok) g_thr_saved_pk = g_thr_pk;
    ev_begin(); log_s("NV saved (page "); log_u(NV_PAGE0 + g_nv_pg); log_s(" slot "); log_u(g_nv_slot - 1u); log_s(")\r\n");
}
/* Erase the page not being appended once it will be needed (current page half full) - only called
 * when the carrier has been gone for over a second, as the erase stalls the CPU ~22 ms. */
static void nv_erase_spare(void){
    uint32_t other = g_nv_pg ^ 1u;
    if (g_nv_slot < NV_SLOTS / 2u || nv_blank((const uint32_t *)NV_BASE(other), 512u)) return;
    if ((TIM2->SR & TIM_SR_CC1IF_Msk) || (COMP1->CSR & COMP_CSR_VALUE)) return;
    nv_unlock();
    FLASH->CR = FLASH_CR_PER | ((NV_PAGE0 + other) << FLASH_CR_PNB_Pos);
    FLASH->CR |= FLASH_CR_STRT;
    flash_wait();
    nv_lock();
    g_nverase++;
    slow_done("flash erase");
    ev_begin(); log_s("NV erased page "); log_u(NV_PAGE0 + other); log_s(" (spare)\r\n");
}

static const char *skip_sp(const char *p);
extern volatile uint8_t g_proto;                    /* 6B receiver (further down) */
static uint8_t b6_have, b6_listen;
static void b6_hunt(void);
static void b6_selftest(void);
static uint8_t b6_console(const char *arg);
static uint8_t sniff_console(const char *arg);
static void proto_set(uint8_t p, const char *why);
static void b6nv_save(void);
static uint8_t g_b6_dirty;
static void rx_wake(uint8_t quiet);
static const char *hexnum(const char *p, uint32_t *v);
/* ---------------- persistent event log in the SPI flash (rev2: U4, W25Q64JV / W25Q128JV) -------
 * The only event log: the one in the MCU's own flash (pages 33-61) was removed on 2026-11-23 to
 * give that space to code. A board without an SPI flash (rev1) runs with no log; the flash is found
 * at boot (JEDEC ID), not by the build.
 * Event lines are copied into g_flb and streamed into the SPI flash, a ring of 4 KB sectors from
 * FW_LOG_BASE to the end of the chip (the first 256 KB hold the firmware-update slots, fwimg.h;
 * 8 or 16 MB, sized from the JEDEC ID). Unlike the MCU's own flash,
 * programming and erasing run inside the chip, so the CPU never stalls; the writer below sends a
 * few bytes per main-loop pass and polls the chip's BUSY bit, never blocking.
 *   Sector layout: a 16-byte header (magic, sequence number, first sequence still valid, ~sequence)
 *   followed by log text. Sector index = sequence % sector count, so the ring order needs no
 *   table. The next sector is erased ahead of use (45 ms typ., 400 ms max inside the chip).
 *   Text is appended with page programs (02h) of at most 64 bytes that never cross a 256-byte
 *   page; a partial page program leaves the rest of the page as it was (W25Q128JV data sheet).
 * Console (a bounded dump: the whole chip would take minutes):
 *   L        the last 64 KB (16 sectors), from the first full line, between FLOG BEGIN / FLOG END
 *   L k N    the last N KB (4 .. 16384)        L a   everything since the last clear
 *   L c      clear: a marker sector, not an erase (erasing 16 MB would take minutes)
 * Data sheet values used (W25Q128JV rev. L): tPP 0.4 / 3 ms, tSE 45 / 400 ms, fR (03h) 50 MHz. */
#define XF_SECT    4096u
#define XF_HDR     16u
#define XF_MAGIC   0x33474C55u            /* "ULG3": ring from FW_LOG_BASE (ULG2 sectors from 0 are ignored) */
#define XF_PROG    64u                    /* bytes per page program, at most */
volatile uint32_t g_flwords = 0, g_flerase = 0, g_flaborts = 0, g_flerr = 0, g_fltest = 0;
static uint32_t g_fl_pg = 0, g_fl_off = 0, g_fl_seq = 0;   /* sector index, next byte in it, its sequence */
static uint32_t g_fl_first = 1;          /* oldest sequence that still counts (set by L c) */
static uint32_t g_xf_n = 0;              /* sectors in the log ring, 0 = no usable log flash */
static uint32_t g_xf_erased = 0;         /* sequence whose sector has been erased ahead, 0 = none */
/* the writer: one operation at a time, a few bytes per pass */
enum { XS_IDLE, XS_POLL, XS_CMD, XS_DATA };
static uint8_t  g_xs = XS_IDLE;
static uint8_t  g_xop;                   /* 1 = erase, 2 = header, 3 = text */
static uint8_t  g_xcmd[4], g_xci;        /* opcode + 24-bit address, bytes sent */
static uint32_t g_xleft;                 /* data bytes still to send in this program */
static uint8_t  g_xhdr[XF_HDR], g_xhi;   /* header being programmed */
static uint32_t g_xbusy_t;               /* when the chip went busy (TIM2 count) */
static uint32_t xf_addr(uint32_t seq){ return FW_LOG_BASE + (seq % g_xf_n) * XF_SECT; }
static uint8_t xf_status(void){ spi1_cs(1); spi1_xfer(0x05); uint8_t s = spi1_xfer(0); spi1_cs(0); return s; }
static void xf_wren(void){ spi1_cs(1); spi1_xfer(0x06); spi1_cs(0); }
/* Blocking helpers (boot, dump, clear only): wait for BUSY to clear, up to `ms` */
static uint8_t xf_wait(uint32_t ms){
    uint32_t t0 = TIM2->CNT;
    while (xf_status() & 1u){ if (TIM2->CNT - t0 > ms * 1000u * CYC_US){ g_flerr++; return 0; } }
    return 1;
}
static void xf_read(uint32_t a, uint8_t *b, uint32_t n){
    spi1_cs(1); spi1_xfer(0x03); spi1_xfer((uint8_t)(a >> 16)); spi1_xfer((uint8_t)(a >> 8)); spi1_xfer((uint8_t)a);
    for (uint32_t i = 0; i < n; i++) b[i] = spi1_xfer(0);
    spi1_cs(0);
}
static void xf_hdr_make(uint8_t *h, uint32_t seq, uint32_t first){
    uint32_t w[4] = { XF_MAGIC, seq, first, ~seq };
    for (int i = 0; i < 16; i++) h[i] = (uint8_t)(w[i >> 2] >> (8 * (i & 3)));
}
/* 1 if the header is intact; *seq / *first from it */
static uint8_t xf_hdr_ok(const uint8_t *h, uint32_t *seq, uint32_t *first){
    uint32_t w[4];
    for (int i = 0; i < 4; i++) w[i] = h[4 * i] | (h[4 * i + 1] << 8) | (h[4 * i + 2] << 16) | ((uint32_t)h[4 * i + 3] << 24);
    if (w[0] != XF_MAGIC || w[3] != ~w[1] || w[1] == 0u) return 0;
    *seq = w[1]; *first = w[2]; return 1;
}
static uint8_t fl_reader(void){ return (TIM2->SR & TIM_SR_CC1IF_Msk) || (COMP1->CSR & COMP_CSR_VALUE); }
/* May the writer touch the bus this pass? Whenever no edge is waiting - also while a reader is
 * talking, so a reader that keeps its carrier on no longer fills g_flb (the rev1 log dropped
 * 92233 lines in one busy session). Safe because a step is at most 4 bytes (~2-3 us at 21 MHz)
 * and the capture unit holds one more edge meanwhile (edges are >= 6 us apart), and because a
 * reply is sent from inside rx_edge (fire() waits for its time, transmits and waits for the
 * stream to drain), so this never runs between a command's last edge and the reply. */
static uint32_t rx_idle_t;
static uint8_t xf_may(void){ return !(TIM2->SR & TIM_SR_CC1IF_Msk); }
/* May the chip start programming or erasing? Sending it bytes draws nothing, but the program /
 * erase that starts when CS rises does (W25Q128JV: up to 25 mA for 0.4-3 ms, an erase 45-400 ms),
 * and may disturb the tag on the shared 3V3. Evidence so far is modest: LJYZN-105 at the default
 * detail, 6 x 20 TID reads interleaved, log off 95, writer committing at once 86, this rule 103;
 * CPH-F206 at L v 2 ~68 % against ~74 % of replies ACKed (single comparison). Requiring the
 * carrier to be off as well dropped 33 lines on the CPH-F206 and did not help it (its multi-step
 * operations fail at random at a ~75 % uplink with any firmware). So the last byte is sent at once
 * and CS is raised after 2 ms without an edge, or at once when g_flb is three quarters full, so a
 * reader that never pauses still cannot make the log lose lines. (rx_idle_t: receiver's last edge.) */
#define XF_QUIET_US 2000u
static uint32_t fl_avail(void){ return (g_flh - g_flt) & (FLB - 1u); }
static uint8_t xf_commit_ok(void){
    if (TIM2->SR & TIM_SR_CC1IF_Msk) return 0;
    if (fl_avail() > (FLB * 3u) / 4u) return 1;            /* about to drop lines: write anyway */
    return (TIM2->CNT - rx_idle_t) > XF_QUIET_US * CYC_US;
}
/* Start the next operation, if one is due: erase ahead, open a new sector, or append text. */
static void xf_next(void){
    uint32_t a;
    if (g_fl_off >= XF_SECT){                           /* sector full: open the next one */
        if (g_xf_erased != g_fl_seq + 1u){ g_xop = 1; a = xf_addr(g_fl_seq + 1u); goto erase; }
        g_fl_seq++; g_fl_pg = g_fl_seq % g_xf_n; g_fl_off = 0; g_xf_erased = 0;
        if (g_fl_first + g_xf_n <= g_fl_seq) g_fl_first = g_fl_seq - g_xf_n + 2u;   /* the ring overwrote it */
        xf_hdr_make(g_xhdr, g_fl_seq, g_fl_first); g_xhi = 0; g_xop = 2; g_xleft = XF_HDR;
        a = xf_addr(g_fl_seq); goto prog;
    }
    if (g_fl_off >= XF_SECT / 2u && g_xf_erased != g_fl_seq + 1u){   /* half full: erase the next */
        g_xop = 1; a = xf_addr(g_fl_seq + 1u); goto erase;
    }
    uint32_t n = fl_avail();
    if (!n || !g_fl_on) return;
    uint32_t room = 256u - (g_fl_off & 255u);
    if (n > room) n = room;
    if (n > XF_PROG) n = XF_PROG;
    if (n > XF_SECT - g_fl_off) n = XF_SECT - g_fl_off;
    g_xop = 3; g_xleft = n; a = xf_addr(g_fl_seq) + g_fl_off;
prog:
    g_xcmd[0] = 0x02; goto cmd;
erase:
    g_xcmd[0] = 0x20;
cmd:
    g_xcmd[1] = (uint8_t)(a >> 16); g_xcmd[2] = (uint8_t)(a >> 8); g_xcmd[3] = (uint8_t)a; g_xci = 0;
    xf_wren();
    spi1_cs(1);
    g_xs = XS_CMD;
}
/* One step of the writer: a status poll, or up to 4 bytes of a command / its data. */
static uint8_t g_up = 0;                 /* a firmware image is being received: the writer keeps off the bus */
static void fl_service(void){
    if (!g_xf_n || g_up) return;
    if (g_xs == XS_IDLE){
        if (!xf_may()) return;
        xf_next();
        return;
    }
    if (!xf_may()) return;                              /* paused; CS may stay low meanwhile */
    switch (g_xs){
    case XS_POLL:
        if (!(xf_status() & 1u)){ g_xs = XS_IDLE; return; }
        if (TIM2->CNT - g_xbusy_t > 1000u * 1000u * CYC_US){ g_flerr++; g_xs = XS_IDLE; }   /* > 1 s: give up */
        return;
    case XS_CMD:
        for (int k = 0; k < 4 && g_xci < 4u; k++) spi1_xfer(g_xcmd[g_xci++]);
        if (g_xci < 4u) return;
        if (g_xop == 1){
            if (!xf_commit_ok()) return;                    /* erase starts when CS rises: wait for quiet */
            spi1_cs(0); g_xf_erased = g_fl_seq + 1u; g_flerase++; g_xbusy_t = TIM2->CNT; g_xs = XS_POLL; return;
        }
        g_xs = XS_DATA;
        return;
    case XS_DATA:
        for (int k = 0; k < 4 && g_xleft; k++, g_xleft--){
            if (g_xop == 2) spi1_xfer(g_xhdr[g_xhi++]);
            else { spi1_xfer((uint8_t)g_flb[g_flt]); g_flt = (g_flt + 1u) & (FLB - 1u); g_fl_off++; }
        }
        if (g_xleft) return;
        if (!xf_commit_ok()) return;                        /* program starts when CS rises: wait for quiet */
        spi1_cs(0);
        if (g_xop == 2) g_fl_off = XF_HDR;
        g_flwords++; g_xbusy_t = TIM2->CNT; g_xs = XS_POLL;
        return;
    default: g_xs = XS_IDLE; return;
    }
}
/* Bring the writer to rest: finish the operation under way and wait for the chip (blocking). */
static void xf_settle(void){
    for (uint32_t i = 0; i < 100000u && g_xs != XS_IDLE && g_xs != XS_POLL; i++){
        if (g_xs == XS_CMD){ while (g_xci < 4u) spi1_xfer(g_xcmd[g_xci++]);
            if (g_xop == 1){ spi1_cs(0); g_xf_erased = g_fl_seq + 1u; g_flerase++; g_xs = XS_POLL; } else g_xs = XS_DATA; }
        else if (g_xs == XS_DATA){
            while (g_xleft){ g_xleft--; if (g_xop == 2) spi1_xfer(g_xhdr[g_xhi++]);
                else { spi1_xfer((uint8_t)g_flb[g_flt]); g_flt = (g_flt + 1u) & (FLB - 1u); g_fl_off++; } }
            spi1_cs(0); if (g_xop == 2) g_fl_off = XF_HDR; g_flwords++; g_xs = XS_POLL;
        }
    }
    if (g_xs == XS_POLL){ xf_wait(1000); g_xs = XS_IDLE; }
}
/* Some writer steps in a row (where rev1 flushed: quiet air). Bounded and non-blocking. */
static void fl_flush(void){
    if (!g_xf_n) return;
    for (uint32_t i = 0; i < 64u && (fl_avail() || g_xs != XS_IDLE); i++){
        if (fl_reader()){ g_flaborts++; return; }
        fl_service();                                   /* never waits: a busy chip just gets polled */
    }
}
/* Open a fresh sector at seq (erase + header), blocking. */
static uint8_t xf_open(uint32_t seq, uint32_t first){
    uint32_t a = xf_addr(seq);
    xf_wren(); spi1_cs(1); spi1_xfer(0x20); spi1_xfer((uint8_t)(a >> 16)); spi1_xfer((uint8_t)(a >> 8)); spi1_xfer((uint8_t)a); spi1_cs(0);
    g_flerase++;
    if (!xf_wait(1000)) return 0;
    uint8_t h[XF_HDR]; xf_hdr_make(h, seq, first);
    xf_wren(); spi1_cs(1); spi1_xfer(0x02); spi1_xfer((uint8_t)(a >> 16)); spi1_xfer((uint8_t)(a >> 8)); spi1_xfer((uint8_t)a);
    for (uint32_t i = 0; i < XF_HDR; i++) spi1_xfer(h[i]);
    spi1_cs(0);
    if (!xf_wait(100)) return 0;
    uint8_t r[XF_HDR]; uint32_t s2, f2; xf_read(a, r, XF_HDR);
    if (!xf_hdr_ok(r, &s2, &f2) || s2 != seq){ g_flerr++; return 0; }
    g_fl_seq = seq; g_fl_pg = seq % g_xf_n; g_fl_first = first; g_fl_off = XF_HDR; g_xf_erased = 0;
    return 1;
}
/* Boot: find where the log continues - the intact header with the highest sequence - and the
 * first unwritten byte in that sector. An MCU reset does not reset the chip: wait out an erase
 * or program that was running first. */
static void fl_init(void){
    uint32_t bytes = board_flash_bytes(g_flash_id);
    g_xf_n = 0;
    if (bytes <= FW_LOG_BASE){ g_fl_on = 0; return; }
    spi1_init();
    if (!xf_wait(1000)){ g_fl_on = 0; return; }        /* stuck busy: run without a log */
    g_xf_n = (bytes - FW_LOG_BASE) / XF_SECT;
    uint32_t best = 0, bfirst = 1;
    uint8_t h[XF_HDR];
    for (uint32_t i = 0; i < g_xf_n; i++){
        uint32_t s, f; xf_read(FW_LOG_BASE + i * XF_SECT, h, XF_HDR);
        if (xf_hdr_ok(h, &s, &f) && s % g_xf_n == i && s > best){ best = s; bfirst = f; }
    }
    if (!best){ if (!xf_open(1, 1)){ g_xf_n = 0; g_fl_on = 0; } return; }
    g_fl_seq = best; g_fl_pg = best % g_xf_n; g_fl_first = bfirst ? bfirst : 1u;
    g_fl_off = XF_SECT;                                 /* full unless a blank byte is found */
    uint8_t b[64];
    for (uint32_t o = XF_HDR; o < XF_SECT; o += sizeof b){
        xf_read(xf_addr(best) + o, b, sizeof b);
        uint32_t k = 0; while (k < sizeof b && b[k] != 0xFFu) k++;
        if (k < sizeof b){ g_fl_off = o + k; break; }
    }
    /* a reset cut the last line short: end it, so the BOOT line that follows starts a line */
    if (g_fl_off > XF_HDR){
        uint8_t c; xf_read(xf_addr(best) + g_fl_off - 1u, &c, 1);
        if (c != '\n'){ const char *m = " (cut short by a reset)\r\n"; while (*m) fl_c(*m++); }
    }
}
/* L c: start a new sector whose header says nothing older counts (an erase of 16 MB would take minutes). */
static void fl_clear(void){
    if (!g_xf_n) return;
    xf_settle();
    g_flt = g_flh;                                      /* drop what was waiting */
    if (!xf_open(g_fl_seq + 1u, g_fl_seq + 1u)) g_flerr++;
    slow_done("flash log clear");
}
/* Dump the last `kb` KB (0 = everything since the last clear), oldest first. Blocking; stops if a
 * reader starts. The first sector is shown from its first full line unless it is the very first. */
static void fl_dump_kb(uint32_t kb){
    if (!g_xf_n){ out_s("FLOG BEGIN pages=0\r\nFLOG END\r\n"); return; }
    fl_flush(); xf_settle();
    while (g_lt != g_lh){ log_pump(); usb_pump(); }     /* whatever is queued goes out first */
    uint32_t oldest = g_fl_first;
    if (g_fl_seq + 2u > g_xf_n && oldest < g_fl_seq + 2u - g_xf_n) oldest = g_fl_seq + 2u - g_xf_n;   /* ring overwrote */
    if (kb){ uint32_t want = (kb + 3u) / 4u; if (g_fl_seq + 1u > want && oldest < g_fl_seq + 1u - want) oldest = g_fl_seq + 1u - want; }
    out_s("FLOG BEGIN pages="); out_u(g_fl_seq + 1u - oldest); out_s("\r\n");
    uint8_t aborted = 0; char prev_c = '\n';
    for (uint32_t seq = oldest; seq <= g_fl_seq && !aborted; seq++){
        uint8_t b[64]; uint32_t s, f;
        xf_read(xf_addr(seq), b, XF_HDR);
        if (!xf_hdr_ok(b, &s, &f) || s != seq) continue;        /* never written or torn: skip */
        uint8_t skip = (seq == oldest && seq != g_fl_first);    /* start at a full line */
        uint32_t end = (seq == g_fl_seq) ? g_fl_off : XF_SECT;
        for (uint32_t o = XF_HDR; o < end && !aborted; o += sizeof b){
            if (COMP1->CSR & COMP_CSR_VALUE){ aborted = 1; break; }
            uint32_t n = (end - o < sizeof b) ? end - o : sizeof b;
            xf_read(xf_addr(seq) + o, b, n);
            for (uint32_t k = 0; k < n; k++){
                uint8_t c = b[k];
                if (c == 0xFFu){ o = end; break; }               /* unwritten: rest of this sector */
                if (skip){ if (c == '\n') skip = 0; continue; }
                if (c == '\r' || c == '\n' || (c >= 0x20u && c < 0x7Fu)){ out_c((char)c); prev_c = (char)c; }
            }
        }
    }
    if (prev_c != '\n') out_s("\r\n");
    out_s(aborted ? "FLOG ABORTED (a reader started)\r\n" : "FLOG END\r\n");
    slow_done("flash log dump");
}
static void fl_dump(void){ fl_dump_kb(64); }
/* L i: what the log flash says - ID, status registers, the current sector's header */
static void fl_info(void){
    log_begin(); log_s("FLOG INFO id="); log_h4(g_flash_id >> 8); log_h4(g_flash_id & 0xFFu);
    log_s(" sectors="); log_u(g_xf_n); log_s(" seq="); log_u(g_fl_seq); log_s(" first="); log_u(g_fl_first);
    log_s(" off="); log_u(g_fl_off); log_s(" writer="); log_u(g_xs);
    if (board_flash_bytes(g_flash_id)){
        if (!g_xf_n) spi1_init();
        else xf_settle();
        uint8_t sr[3]; static const uint8_t rc[3] = { 0x05, 0x35, 0x15 };
        for (int i = 0; i < 3; i++){ spi1_cs(1); spi1_xfer(rc[i]); sr[i] = spi1_xfer(0); spi1_cs(0); }
        log_s(" sr1="); log_h4(sr[0]); log_s(" sr2="); log_h4(sr[1]); log_s(" sr3="); log_h4(sr[2]);
        uint8_t h[XF_HDR]; xf_read(g_xf_n ? xf_addr(g_fl_seq) : FW_LOG_BASE, h, XF_HDR);
        log_s(" hdr=");
        for (uint32_t i = 0; i < XF_HDR; i++){ log_c("0123456789ABCDEF"[h[i] >> 4]); log_c("0123456789ABCDEF"[h[i] & 15u]); }
    }
    log_s("\r\n");
}
/* L [a | k N] */
static void fl_dump_arg(const char *arg){
    uint32_t kb = 64;
    if (*arg == 'a') kb = 0;
    else if (*arg == 'k'){ uint32_t v = 0; const char *t = skip_sp(arg + 1); while (*t >= '0' && *t <= '9') v = v * 10u + (uint32_t)(*t++ - '0'); if (v >= 4u && v <= 16384u) kb = v; }
    fl_dump_kb(kb);
}

/* ---------------- firmware update over the console (app/fwimg.h, tools/fwupdate.py) -------------
 * The image goes into the SPI flash's slot NEW; the bootloader installs it at the next reset and
 * keeps the firmware it replaces in slot PREV. Boards without an SPI flash refuse U b; U d still
 * reaches the ST system bootloader (USB DFU) on any board.
 *   U i                    what runs (its own fw_info_t) and what the two slots hold
 *   U b SIZE CRC VER BRD   (hex) start an image: size and CRC as fwimage.py patched them, build
 *                          version, board rev. Refused with a carrier present, for another board or
 *                          a bad size. Stops the log writer until U e / U a.
 *   U w OFF HEX...         image bytes from offset OFF (hex), in order, at most 64 per line
 *   U e                    end: read the slot back, check its CRC and the image's own fw_info_t;
 *                          the slot is then PEND and the next reset installs it
 *   U a                    abandon a transfer (the slot stays RECV: never installed)
 *   U r                    reset now                U p   reset and restore slot PREV (rollback)
 *   U d                    reset into the ST system bootloader (USB DFU); a power cycle or SWD
 *                          reset brings the tag firmware back
 * A new image runs on trial (watchdog on, ~32 s) and confirms itself after FW_CONFIRM_MS.
 * A transfer with no U w for 10 s is abandoned (the log writer resumes). */
#ifndef FW_VERSION
#define FW_VERSION 0u
#endif
#define FW_SELF ((const volatile fw_info_t *)(FW_APP_BASE + FW_INFO_OFF))
__attribute__((section(".app_info"), used))
const fw_info_t g_fw_info = { FW_INFO_MAGIC, 0u, 0u, FW_VERSION, BOARD_REV, { 0u, 0u, 0u } };
static uint8_t  g_up_fl_on = 0, g_fw_confirmed = 0;
static uint32_t g_up_off = 0, g_up_t = 0;   /* next offset; g_ms of the last U b / U w */
static fw_slot_t g_up_hdr;
static void crc_start(void){
    RCC->AHB1ENR |= RCC_AHB1ENR_CRCEN; (void)RCC->AHB1ENR;
    CRC->INIT = 0xFFFFFFFFu; CRC->POL = 0x04C11DB7u;
    CRC->CR = CRC_CR_REV_IN_0 | CRC_CR_REV_IN_1 | CRC_CR_REV_OUT | CRC_CR_RESET;
}
static uint32_t crc_words(const uint32_t *w, uint32_t n){ crc_start(); for (uint32_t i = 0; i < n; i++) CRC->DR = w[i]; return ~CRC->DR; }
/* A slot's image, fw_info_t.crc read as 0 (fwimg.h) */
static uint32_t up_slot_crc(uint32_t slot, uint32_t size){
    uint32_t b[16];
    crc_start();
    for (uint32_t o = 0; o < size; o += sizeof b){
        uint32_t n = size - o < sizeof b ? size - o : sizeof b;
        xf_read(slot + FW_SLOT_DATA + o, (uint8_t *)b, n);
        for (uint32_t i = 0; i < n / 4u; i++) CRC->DR = (o + 4u * i == FW_INFO_CRC_OFF) ? 0u : b[i];
    }
    return ~CRC->DR;
}
static uint8_t up_prog(uint32_t a, const uint8_t *b, uint32_t n){
    xf_wren(); spi1_cs(1); spi1_xfer(0x02); spi1_xfer((uint8_t)(a >> 16)); spi1_xfer((uint8_t)(a >> 8)); spi1_xfer((uint8_t)a);
    for (uint32_t i = 0; i < n; i++) spi1_xfer(b[i]);
    spi1_cs(0);
    return xf_wait(100);
}
static uint8_t up_erase(uint32_t a){
    xf_wren(); spi1_cs(1); spi1_xfer(0x20); spi1_xfer((uint8_t)(a >> 16)); spi1_xfer((uint8_t)(a >> 8)); spi1_xfer((uint8_t)a); spi1_cs(0);
    return xf_wait(1000);
}
static uint8_t up_hdr(uint32_t slot, fw_slot_t *h){
    xf_read(slot, (uint8_t *)h, sizeof *h);
    return h->magic == FW_SLOT_MAGIC && crc_words(&h->magic, 5) == h->hcrc;
}
static const char *up_state(uint32_t st){
    switch (st){
    case FW_ST_RECV: return "recv"; case FW_ST_PEND: return "pend"; case FW_ST_INST: return "inst";
    case FW_ST_TRIAL: return "trial"; case FW_ST_OK: return "ok"; case FW_ST_FAIL: return "fail";
    default: return "?";
    }
}
static void up_end(void){ if (g_up){ g_up = 0; g_fl_on = g_up_fl_on; } }
__attribute__((noreturn)) static void up_reset(uint32_t req){
    while (g_lt != g_lh){ log_pump(); usb_pump(); }          /* the reply goes out first */
    for (uint32_t t0 = TIM2->CNT; TIM2->CNT - t0 < 50000u * CYC_US; ) usb_pump();
    if (g_xf_n) xf_settle();
    if (req){
        RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN | RCC_APB1ENR1_RTCAPBEN; (void)RCC->APB1ENR1;
        PWR->CR1 |= PWR_CR1_DBP; TAMP->BKP0R = req;
    }
    usb_pullup(0);
    for (volatile uint32_t i = 0; i < 2000000u; i++) { }   /* ~20 ms unplugged: the host lets the port go */
    NVIC_SystemReset();
}
static void up_info(void){
    log_begin(); log_s("FW running version="); log_u(FW_SELF->version); log_s(" board="); log_u(FW_SELF->board);
    log_s(" size="); log_u(FW_SELF->size); log_s(" crc="); log_h8(FW_SELF->crc);
    log_s(FW_SELF->size ? "" : " (not patched: built without fwimage.py?)");
    log_s(" confirmed="); log_u(g_fw_confirmed); log_s("\r\n");
    if (!g_xf_n){ log_begin(); log_s("FW slots none (no SPI flash)\r\n"); return; }
    if (!g_up) xf_settle();
    static const char *const nm[2] = { "NEW", "PREV" };
    for (uint32_t k = 0; k < 2u; k++){
        fw_slot_t h; uint32_t slot = k ? FW_SLOT_PREV : FW_SLOT_NEW;
        log_begin(); log_s("FW slot "); log_s(nm[k]);
        if (!up_hdr(slot, &h)) log_s(" empty");
        else {
            log_s(" state="); log_s(up_state(h.state)); log_s(" version="); log_u(h.version);
            log_s(" board="); log_u(h.board); log_s(" size="); log_u(h.size); log_s(" crc="); log_h8(h.crc);
            log_s(" tries="); log_u((uint32_t)__builtin_popcount(~h.tries));
        }
        log_s("\r\n");
    }
}
/* After FW_CONFIRM_MS of running: an image on trial confirms itself (slot NEW TRIAL -> OK). */
static void fw_confirm(void){
    g_fw_confirmed = 1;
    if (!g_xf_n) return;
    xf_settle();
    fw_slot_t h;
    if (!up_hdr(FW_SLOT_NEW, &h) || h.state != FW_ST_TRIAL || h.crc != FW_SELF->crc) return;
    uint32_t st = FW_ST_OK;
    up_prog(FW_SLOT_NEW + __builtin_offsetof(fw_slot_t, state), (const uint8_t *)&st, 4);
    ev_begin(); log_s("FW update confirmed: version "); log_u(FW_SELF->version); log_s(" runs\r\n");
}
static uint8_t hexbyte(const char *p, uint8_t *v){
    uint32_t x = 0;
    for (int i = 0; i < 2; i++){
        char c = p[i]; uint32_t d;
        if (c >= '0' && c <= '9') d = (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = (uint32_t)(c - 'A' + 10);
        else return 0;
        x = (x << 4) | d;
    }
    *v = (uint8_t)x; return 1;
}
/* U ...: 1 = handled and answered here, 0 = plain ERR */
static uint8_t console_update(const char *arg){
    const char *q; uint32_t a;
    char c = *arg; arg = skip_sp(arg + (c ? 1 : 0));
    if (c == 'i'){ up_info(); return 1; }
    if (c == 'r'){ log_begin(); log_s("OK U r\r\n"); up_reset(0); }
    if (c == 'd'){ log_begin(); log_s("OK U d: ST system bootloader (USB DFU)\r\n"); up_reset(FW_REQ_ROM); }
    if (c == 'p'){ if (!g_xf_n) return 0; log_begin(); log_s("OK U p: restoring the previous firmware\r\n"); up_reset(FW_REQ_PREV); }
    if (c == 'a'){ up_end(); log_begin(); log_s("OK U a\r\n"); return 1; }
    if (c == 'b'){
        uint32_t size, crc, ver, brd;
        q = hexnum(arg, &size); if (q) q = hexnum(q, &crc); if (q) q = hexnum(q, &ver); if (q) q = hexnum(q, &brd);
        const char *why = !q ? "usage: U b SIZE CRC VERSION BOARD (hex)"
            : !g_xf_n ? "no SPI flash: update over USB needs one (U d: ST USB DFU instead)"
            : (COMP1->CSR & COMP_CSR_VALUE) ? "a reader carrier is present"
            : brd != BOARD_REV ? "image built for another board"
            : (size < FW_INFO_OFF + sizeof(fw_info_t) || size > FW_APP_MAX || (size & 7u)) ? "bad size" : 0;
        if (why){ log_begin(); log_s("ERR U b: "); log_s(why); log_s("\r\n"); return 1; }
        if (!g_up){ g_up_fl_on = g_fl_on; g_fl_on = 0; xf_settle(); g_up = 1; }
        fw_slot_t *h = &g_up_hdr;
        h->magic = FW_SLOT_MAGIC; h->size = size; h->crc = crc; h->version = ver; h->board = brd;
        h->hcrc = crc_words(&h->magic, 5); h->state = FW_ST_RECV; h->tries = 0xFFFFFFFFu;
        if (!up_erase(FW_SLOT_NEW) || !up_prog(FW_SLOT_NEW, (const uint8_t *)h, sizeof *h)){
            up_end(); log_begin(); log_s("ERR U b: SPI flash erase / program failed\r\n"); return 1;
        }
        g_up_off = 0; g_up_t = g_ms;
        log_begin(); log_s("OK U b "); log_u(size); log_s(" bytes\r\n");
        return 1;
    }
    if (c == 'w'){
        uint8_t b[64]; uint32_t n = 0;
        q = hexnum(arg, &a);
        if (!g_up){ log_begin(); log_s("ERR U w: no transfer (U b first)\r\n"); return 1; }
        q = q ? skip_sp(q) : 0;
        if (q) while (n < sizeof b && hexbyte(q, &b[n])){ q += 2; n++; }
        if (!q || a != g_up_off || *q || !n || a + n > g_up_hdr.size){   /* the tool resends from "expect" */
            log_begin(); log_s("ERR U w: bad line, expect "); log_h8(g_up_off); log_s("\r\n"); return 1;
        }
        for (uint32_t i = 0; i < n; ){                          /* in pieces that stay inside one 256-byte page */
            uint32_t sa = FW_SLOT_NEW + FW_SLOT_DATA + a + i;
            if (!(sa & (XF_SECT - 1u)) && !up_erase(sa)){ log_begin(); log_s("ERR U w: erase failed\r\n"); return 1; }
            uint32_t k = 256u - (sa & 255u);
            if (k > n - i) k = n - i;
            if (!up_prog(sa, b + i, k)){ log_begin(); log_s("ERR U w: program failed\r\n"); return 1; }
            i += k;
        }
        g_up_off += n; g_up_t = g_ms;
        log_begin(); log_s("OK U w "); log_h8(g_up_off); log_s("\r\n");
        return 1;
    }
    if (c == 'e'){
        fw_slot_t *h = &g_up_hdr; fw_info_t fi;
        const char *why = 0;
        if (!g_up) why = "no transfer";
        else if (g_up_off != h->size) why = "image incomplete";
        else {
            xf_read(FW_SLOT_NEW + FW_SLOT_DATA + FW_INFO_OFF, (uint8_t *)&fi, sizeof fi);
            if (fi.magic != FW_INFO_MAGIC || fi.size != h->size || fi.crc != h->crc || fi.board != h->board) why = "the image's own record does not match";
            else if (up_slot_crc(FW_SLOT_NEW, h->size) != h->crc) why = "CRC check failed";
        }
        if (why){ up_end(); log_begin(); log_s("ERR U e: "); log_s(why); log_s("\r\n"); return 1; }
        uint32_t st = FW_ST_PEND;
        up_prog(FW_SLOT_NEW + __builtin_offsetof(fw_slot_t, state), (const uint8_t *)&st, 4);
        up_end();
        ev_begin(); log_s("FW update received: version "); log_u(h->version); log_s(", "); log_u(h->size); log_s(" bytes, installs at the next reset\r\n");
        log_begin(); log_s("OK U e\r\n");
        return 1;
    }
    return 0;
}

/* ---------------- console (USART1 RX via circular DMA, or the g_cmd mailbox over SWD) ----------
 * Lines end in LF. Replies and the dump are plain "KEY values" lines so a host tool can parse them:
 *   d                 dump: MEM RES/EPC/TID/USER words, LOCK digits, FLAGS
 *   r                 factory reset (un-kill, unlock, default EPC/TID, zero passwords and user)
 *   w B A HHHH ...    write words into bank B (0 res, 1 epc, 2 tid, 3 user) from word A, ignoring locks
 *   l DDDDD           lock state digits for kill/access/epc/tid/user (0 open 1 perma-open 2 locked 3 permalocked)
 *   k 0|1             killed flag        f 0|1  reply to every Query        h 0|1  handles < 0x8000
 *   s                 statistics         save   write the image to flash now
 *   z T U [R [E]]     memory sizes: TID T words, User U words, Reserved R words (4-12: kill, access, then
 *                     vendor words such as a Monza 4QT's), EPC memory E words after the PC (0-31; longer than
 *                     the PC says = a card whose EPC bank holds more than its EPC). R / E left out: 4 / 0
 * The image is also saved by itself shortly after the reader's carrier goes away. */
#define RXSZ 128u
static uint8_t  g_rx[RXSZ];
static uint32_t g_rxr = 0;
static char     g_line[168];           /* the USB line; U w lines are "U w OFFSET " + 128 hex digits */
static uint8_t  g_ll = 0;
static char     g_uline[96];           /* the UART's line, assembled separately (console_poll) */
static uint8_t  g_ull = 0;
static uint8_t  g_lovf = 0, g_ulovf = 0;   /* the line being assembled did not fit (USB / UART) */
/* A line longer than its buffer is refused, not run cut short (a long "w" wrote a truncated last
 * word and answered OK). The reply names the start of the line; no OK / ERR <line> echo is possible. */
COLD static void console_too_long(const char *l, uint32_t max){
    log_begin(); log_s("ERR line too long (max "); log_u(max); log_s(" characters): ");
    for (int i = 0; i < 24 && l[i]; i++) log_c(l[i]);
    log_s("...\r\n");
}
static void uart_rx_init(void){
    USART1->CR1 &= ~USART_CR1_UE;
    USART1->CR3 |= USART_CR3_DMAR;
    USART1->CR1 |= USART_CR1_UE;
    DMAMUX1_Channel1->CCR = 24u;                        /* USART1_RX request */
    DMA1_Channel2->CPAR = (uint32_t)&USART1->RDR;
    DMA1_Channel2->CMAR = (uint32_t)g_rx;
    DMA1_Channel2->CNDTR = RXSZ;
    DMA1_Channel2->CCR = (1u << 7) | (1u << 5) | 1u;    /* MINC, circular, 8-bit, enable */
}
static int rx_get(void){
    uint32_t w = (RXSZ - DMA1_Channel2->CNDTR) & (RXSZ - 1u);
    if (w == g_rxr) return -1;
    int c = g_rx[g_rxr]; g_rxr = (g_rxr + 1u) & (RXSZ - 1u);
    return c;
}
COLD static void log_kv(const char *key, uint32_t v){ log_s(key); log_u(v); }   /* " key=" + decimal value */
COLD static void log_words(const char *name, uint8_t bank){
    log_s(name);
    for (uint32_t i = 0; i < bank_len(bank); i++){ uint16_t w = 0; bank_word(bank, i, &w); log_c(' '); log_h4(w); }
    log_s("\r\n");
}
/* Detector idle level measured at boot (ADC counts), and the video-amplifier gain it implies.
 * rev2 boards exist with R4 = 39k (gain 4.9, idle ~258) and R4 = 100k (gain 11, idle ~580,
 * measured 2026-11-22); the idle level is the pedestal of R1's bias current times the gain. The
 * receiver itself does not care (its thresholds are relative to the measured idle and carrier),
 * but the reader power a regression needs does, so the dump reports it for the tools. "?" =
 * outside both ranges, e.g. a reader carrier already on at boot (idle then reads high). */
static uint16_t g_idle;
static const char *gain_name(uint16_t idle){
#if BOARD_REV == 2
    if (idle >= 150u && idle < 400u) return "4.9";
    if (idle >= 400u && idle < 1000u) return "11";
#else
    (void)idle;
#endif
    return "?";
}
/* What the tag currently holds - i.e. what the reader under test has done to it. */
COLD static void log_dump(void){
    log_begin();
    log_words("MEM RES", 0);             /* kill password (2 words), access password (2 words), extra words */
    log_words("MEM EPC", 1);             /* StoredCRC, PC, EPC */
    log_words("MEM TID", 2);
    log_words("MEM USER", 3);
    log_s("LOCK ");                      /* kill/access/epc/tid/user: 0 open 1 perma-open 2 locked 3 permalocked */
    for (int f = 0; f < 5; f++) log_c((char)('0' + g_lock[f]));
    log_kv("\r\nFLAGS killed=", g_killed); log_kv(" force=", g_force);
    log_kv(" msb0=", g_handle_msb0); log_kv(" tidlen=", g_tid_len); log_kv(" userlen=", g_user_len);
    log_kv(" persist=", g_persist); log_kv(" s1ms=", g_s1_ms); log_kv(" s23ms=", g_s23_ms);
    log_kv(" sectimeout=", g_sectimeout_ms); log_kv(" t2tpri=", g_t2_tpri); log_kv(" porms=", g_por_us / 1000u); log_kv(" dlyus=", g_dly_us); log_kv(" floor=", g_floor);
    log_s(" flags="); for (int i = 0; i < 4; i++) log_c(g_inv[i] ? 'B' : 'A'); log_s(g_sl ? "+SL" : "");
    log_kv(" verbose=", g_verbose); log_kv(" unsaved=", g_nv_dirty);
    log_kv(" saves=", g_nvsaves); log_s("\r\n");
    for (int i = 0; i < FK_N; i++) if (g_fault[i].action){
        log_s("FAULT "); log_s(fk_name[i]); log_c(' '); log_s(fa_name[g_fault[i].action]);
        log_s(" param="); log_h4(g_fault[i].param); log_kv(" count=", g_fault[i].count);
        log_kv(" pct=", g_fault[i].pct); log_s("\r\n");
    }
    log_s("VENDOR nxpcfg="); log_h4(g_nxp_cfg); log_kv(" psf=", g_nxp_psf); log_kv(" readprotect=", g_nxp_rp);
    log_s(" qt="); log_h4(g_qt); if (g_qt_vol_valid){ log_s(" qt_volatile="); log_h4(g_qt_volatile); }
    log_s(" eas_code="); log_h8(g_eas_hi); log_h8(g_eas_lo); log_s("\r\n");
    log_s("BOARD build=" BOARD_NAME " flash=");
    if (g_flash_id){ for (int i = 5; i >= 0; i--) log_c("0123456789ABCDEF"[(g_flash_id >> (4 * i)) & 0xFu]); }
    else log_s("none");                  /* 3-byte JEDEC ID: EF4017 W25Q64, EF4018 W25Q128 */
    if (g_flash_id){ log_kv(" flashkb=", board_flash_bytes(g_flash_id) / 1024u); }   /* 0 = size not understood */
    /* the boot WARNING usually goes out before the PC has the USB console open, so repeat it here */
    log_s((g_flash_id != 0u) == (BOARD_SPI_FLASH != 0) ? " match=1" : " match=0 WARNING: image built for the other board");
    log_kv(" idle=", g_idle); log_s(" gain="); log_s(gain_name(g_idle));
    log_kv(" fw=", FW_SELF->version); log_s(g_proto ? " proto=6b" : " proto=gen2"); if (g_sniff) log_s(" sniff=1");
    log_s("\r\n");
    log_s("DUMP END\r\n");
}
COLD static const char *skip_sp(const char *p){ while (*p == ' ') p++; return p; }
/* Parse a hex number; returns the position after it, or 0 if there is none. */
COLD static const char *hexnum(const char *p, uint32_t *v){
    p = skip_sp(p); uint32_t x = 0; int n = 0;
    for (;; p++, n++){
        char c = *p; uint32_t d;
        if (c >= '0' && c <= '9') d = (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = (uint32_t)(c - 'A' + 10);
        else break;
        if (x >> 28) return 0;                          /* more than 32 bits: refused, not wrapped */
        x = (x << 4) | d;
    }
    if (!n) return 0;
    *v = x; return p;
}
COLD static uint8_t word_is(const char **pp, const char *w){
    const char *p = skip_sp(*pp); size_t i = 0;
    while (w[i] && p[i] == w[i]) i++;
    if (w[i] || (p[i] && p[i] != ' ')) return 0;
    *pp = p + i; return 1;
}
COLD static const char *decnum(const char *p, uint32_t *v){
    p = skip_sp(p); uint32_t x = 0; int n = 0;
    for (; *p >= '0' && *p <= '9'; p++, n++){
        uint32_t d = (uint32_t)(*p - '0');
        if (x > (0xFFFFFFFFu - d) / 10u) return 0;      /* overflow: refused, not wrapped */
        x = x * 10u + d;
    }
    if (!n) return 0;
    *v = x; return p;
}
/* x clear | x <kind> <action> [param-hex [count [pct]]]   (see the fault injection comment) */
COLD static uint8_t console_fault(const char *arg){
    if (word_is(&arg, "clear")){ fault_clear(); return 1; }
    int kind = -1, act = -1;
    for (int i = 0; i < FK_N; i++) if (word_is(&arg, fk_name[i])){ kind = i; break; }
    if (kind < 0) return 0;
    for (int i = 0; i < FA_N; i++) if (word_is(&arg, fa_name[i])){ act = i; break; }
    if (act < 0) return 0;
    uint32_t param = 0, count = 0, pct = 0; const char *q = hexnum(arg, &param);
    if (q){ q = decnum(q, &count); if (q) decnum(q, &pct); }
    if (pct > 100u || count > 0xFFFFu || param > 0xFFFFu) return 0;
    g_fault[kind].action = (uint8_t)act; g_fault[kind].param = (uint16_t)param;
    g_fault[kind].count = (uint16_t)count; g_fault[kind].pct = (uint8_t)pct;
    return 1;
}

/* ---------------- ADC capture (debug: what a reader sends, at any modulation depth) ----------------
 * "A [D [N]]": wait up to 10 s for a carrier, then for the detector to dip D % (default 10) of the
 * way from the carrier level towards idle, and record ADCCAP_N samples, each the mean of N (default
 * 8) conversions of 447 ns (3.6 us, 14.3 ms in all), as 8 bits (12-bit >> 4). Dumped as
 *   ADCCAP n=.. dec=.. ns=.. idle=.. carrier=.. pre=..   then hex lines   then ADCCAP_END
 * The first `pre` samples are from before the trigger. Blocks the tag meanwhile (USB is still served
 * while waiting, not during the recording). The buffer is the edge trace's (the two never run together;
 * there is no spare RAM: the CCM SRAM is the top 10 KB of it, see tag_app.ld). */
#define ADCCAP_N (2u * TRACE_N)
#define ADCCAP_PRE 400u
#define g_adccap ((uint8_t *)g_trace)
/* fine: store (sample - carrier + 128) at full ADC resolution, clamped to 0..255 - for small changes
 * on top of the carrier (a nearby tag's backscatter), the reader's dips clip at 0. "A D N f". */
static uint8_t adc_q(uint32_t s, uint32_t c, uint8_t fine){
    if (!fine) return (uint8_t)(s >> 4);
    int32_t d = (int32_t)s - (int32_t)c + 128;
    return (uint8_t)(d < 0 ? 0 : d > 255 ? 255 : d);
}
static void adc_capture(uint32_t dip, uint32_t dec, uint8_t fine){
    uint16_t idle = g_idle;
    scratch_taken();                                     /* the capture goes into the trace buffer */
    uint32_t t0 = TIM2->CNT, c = 0;
    for (;;){                                            /* carrier: 1024-sample mean well above idle */
        usb_pump();                                      /* keep the host's control requests answered */
        c = adc_mean(1024);
        if (c > idle + 3u * g_floor) break;
        if (TIM2->CNT - t0 > 10000000u * CYC_US){ out_s("ADCCAP TIMEOUT no carrier\r\n"); return; }
    }
    c = adc_mean(4096);
    uint32_t thr = c - (c - idle) * dip / 100u, w = 0, n = 0;
    t0 = TIM2->CNT;
    for (;;){                                            /* ring of pre-trigger samples, then the trigger */
        uint32_t s = 0;
        for (uint32_t k = 0; k < dec; k++) s += adc_wait_sample();
        s /= dec;
        g_adccap[w] = adc_q(s, c, fine); w = (w + 1u) % ADCCAP_PRE;
        if (n < ADCCAP_PRE) n++;
        else if (s < thr) break;
        if (!(w & 63u)){ usb_poll(1); IWDG->KR = 0xAAAAu; if (TIM2->CNT - t0 > 10000000u * CYC_US){ out_s("ADCCAP TIMEOUT no dip\r\n"); return; } }
    }
    for (uint32_t i = ADCCAP_PRE; i < ADCCAP_N; i++){
        uint32_t s = 0;
        for (uint32_t k = 0; k < dec; k++) s += adc_wait_sample();
        g_adccap[i] = adc_q(s / dec, c, fine);
    }
    for (uint32_t k = 0; k < w; k++){                    /* unroll the pre-trigger ring in place */
        uint8_t first = g_adccap[0];
        for (uint32_t i = 0; i + 1u < ADCCAP_PRE; i++) g_adccap[i] = g_adccap[i + 1u];
        g_adccap[ADCCAP_PRE - 1u] = first;
    }
    out_s("ADCCAP n="); out_u(ADCCAP_N); out_s(" dec="); out_u(dec); out_s(" ns="); out_u(ADC_SAMPLE_NS * dec);
    out_s(" idle="); out_u(idle); out_s(" carrier="); out_u(c); out_s(" pre="); out_u(ADCCAP_PRE);
    out_s(fine ? " fine=1" : " fine=0");
    for (uint32_t i = 0; i < ADCCAP_N; i++){
        if (!(i & 63u)) out_s("\r\n");
        out_c("0123456789ABCDEF"[g_adccap[i] >> 4]); out_c("0123456789ABCDEF"[g_adccap[i] & 15u]);
    }
    out_s("\r\nADCCAP_END\r\n");
}
static void selftest_run(void);
COLD static void console_line(const char *s){
    uint8_t ok = 1; uint32_t a, b, v;
    const char *p = skip_sp(s), *q;
    char c = *p; const char *arg = skip_sp(p + (c ? 1 : 0));
    if (p[0] == 's' && p[1] == 'a'){ nv_save(); if (g_b6_dirty) b6nv_save(); }   /* save: the Gen2 image and the 6B store */
    else if (c == 'd'){ log_dump(); return; }
    else if (c == 's'){ log_stats(); return; }
    else if (c == 'r'){ tag_factory_reset(); }
    else if (c == 'f'){ g_force = (*arg == '0' || *arg == '1') ? (uint8_t)(*arg - '0') : (uint8_t)(g_force ^ 1u); }
    else if (c == 'h'){ g_handle_msb0 = (*arg == '0' || *arg == '1') ? (uint8_t)(*arg - '0') : (uint8_t)(g_handle_msb0 ^ 1u); g_nv_dirty = 1; }
    else if (c == 'x'){ ok = console_fault(arg); }
    else if (c == 'p'){                                  /* p 0|1 [S1ms [S23ms]]: flag persistence */
        q = decnum(arg, &a);
        if (!q || a > 1u) ok = 0;
        else {
            g_persist = (uint8_t)a;
            if ((q = decnum(q, &b)) != 0){ g_s1_ms = b; if (decnum(q, &v)) g_s23_ms = v; }
        }
    }
    else if (c == 'e'){                                  /* e CFG QT PSF RP (hex): vendor state */
        uint32_t cfg, qt, psf, rp;
        q = hexnum(arg, &cfg); if (q) q = hexnum(q, &qt); if (q) q = hexnum(q, &psf); if (q) q = hexnum(q, &rp);
        if (!q || cfg > 0xFFFFu || qt > 0xFFFFu || psf > 1u || rp > 1u) ok = 0;
        else { g_nxp_cfg = (uint16_t)cfg; g_qt = (uint16_t)qt; g_nxp_psf = (uint8_t)psf; g_nxp_rp = (uint8_t)rp; g_qt_vol_valid = 0; g_nv_dirty = 1; }
    }
    else if (c == 'E'){                                  /* E HHHHHHHH HHHHHHHH: EAS alarm code (RAM) */
        uint32_t hi, lo;
        q = hexnum(arg, &hi); if (q) q = hexnum(q, &lo);
        if (!q) ok = 0; else { g_eas_hi = hi; g_eas_lo = lo; }
    }
    else if (c == 'a'){                                  /* a: arm the raw edge trace (dumped when full); a d: dump now */
        if (*arg == 'd'){ if (g_trace_n <= TRACE_N){ g_trace_len = g_trace_n; g_trace_n = TRACE_N; } else ok = 0; }
        else { scratch_taken(); g_trace_len = TRACE_N; g_trace_n = 0; }
    }
    else if (c == 'g'){ q = decnum(arg, &a); if (q && a >= FLOOR_MIN && a <= FLOOR_MAX){ g_floor = a; g_nv_dirty = 1; } else ok = 0; }  /* g N: carrier floor, counts (kept with the image) */
    else if (c == 'j'){ q = decnum(arg, &a); if (q && a <= 15000u) g_dly_us = a; else ok = 0; }  /* j N: delayed-reply time, us */
    else if (c == 'c'){ q = decnum(arg, &a); if (q && a >= 1u && a <= 50u) g_por_us = a * 1000u; else ok = 0; } /* c N: power-loss ms */
    else if (c == 'o'){ q = decnum(arg, &a); if (q && a <= 64u) g_t2_tpri = a; else ok = 0; }   /* o N: T2(max) in Tpri */
    else if (c == 'y'){ q = decnum(arg, &a); if (q) g_sectimeout_ms = a; else ok = 0; }   /* y ms: security timeout */
    else if (c == 'z'){                                  /* z TIDwords USERwords [RESwords [EPCwords]]: memory the tag offers */
        uint32_t r = 4u, e = 0u;                         /* left out: Reserved = kill + access, EPC memory = PC length */
        q = decnum(arg, &a); if (q) q = decnum(q, &b);
        if (q && *skip_sp(q)){
            const char *q3 = decnum(q, &r);
            if (!q3) ok = 0;
            else if (*skip_sp(q3) && !decnum(q3, &e)) ok = 0;
        }
        if (!q || a < 2u || a > TID_WORDS_MAX || b > USER_WORDS_MAX || r < 4u || r > RES_WORDS_MAX || e > EPC_WORDS_MAX) ok = 0;
        else {
            for (uint32_t i = a; i < TID_WORDS_MAX; i++) g_tid[i] = 0;
            for (uint32_t i = b; i < USER_WORDS_MAX; i++) g_user[i] = 0;
            for (uint32_t i = r; i < RES_WORDS_MAX; i++) g_reserved[i] = 0;
            g_tid_len = (uint8_t)a; g_user_len = (uint8_t)b; g_res_len = (uint8_t)r; g_epc_mem = (uint8_t)e; g_nv_dirty = 1;
            pc_fix();
        }
    }
    else if (c == 't'){ selftest_run(); return; }
    else if (c == 'U'){ if (console_update(arg)) return; ok = 0; }
    else if (c == 'S'){ if (sniff_console(arg)) return; ok = 0; }   /* Gen2 sniffer (experimental) */
    else if (c == 'M'){                                  /* M gen2 | M 6b: which protocol the tag speaks */
        if (word_is(&arg, "6b")){ b6_listen = word_is(&arg, "listen"); g_sniff = 0; proto_set(1, "console"); }
        else if (word_is(&arg, "gen2")){ b6_listen = 0; proto_set(0, "console"); g_sniff = word_is(&arg, "sniff"); }
        else if (*arg) ok = 0;
    }
    else if (c == 'B'){ if (b6_console(arg)) return; ok = 0; }   /* 6B memory / self-test */
    else if (c == 'A'){                                  /* A [dip% [decimation]]: ADC capture */
        uint32_t d = 10u, n = 8u; q = decnum(arg, &d); const char *q2 = q ? decnum(q, &n) : 0;
        uint8_t fine = q2 && *skip_sp(q2) == 'f';
        if (d < 2u || d > 90u || n < 1u || n > 64u) ok = 0; else { adc_capture(d, n, fine); return; }
    }
    else if (c == 'L'){                                  /* L: dump flash log; L c: clear; L 0|1: off / on */
        if (!*arg){ fl_dump(); return; }
        else if (*arg == 'a' || *arg == 'k'){ fl_dump_arg(arg); return; }   /* all / last N KB */
        else if (*arg == 'i'){ fl_info(); return; }
        else if (*arg == 'c'){ if (COMP1->CSR & COMP_CSR_VALUE) ok = 0; else fl_clear(); }
        else if (*arg == '0') g_fl_on = 0;
        else if (*arg == '1'){ if (g_xf_n) g_fl_on = 1; else ok = 0; }   /* no SPI flash: nothing to log to */
        else if (*arg == 'v'){ const char *t = skip_sp(arg + 1); if (*t >= '0' && *t <= '2') g_fl_lvl = (uint8_t)(*t - '0'); else ok = 0; }
        else if (*arg == 't'){                           /* L t N: N filler event lines (tests the log, max 50) */
            q = decnum(skip_sp(arg + 1), &a);
            if (!q || a > 50u) ok = 0;
            else for (uint32_t i = 0; i < a; i++){ ev_begin(); log_s("FLOG TEST line "); log_u(++g_fltest); log_s("\r\n"); }
        }
        else ok = 0;
    }
    else if (c == 'v'){ if (*arg >= '0' && *arg <= '2') g_verbose = (uint8_t)(*arg - '0'); else ok = 0; }
    else if (c == 'k'){ if (*arg == '0' || *arg == '1'){ g_killed = (uint8_t)(*arg - '0'); g_nv_dirty = 1; } else ok = 0; }
    else if (c == 'l'){
        uint8_t nl[5];
        for (int i = 0; i < 5; i++){ if (arg[i] < '0' || arg[i] > '3'){ ok = 0; break; } nl[i] = (uint8_t)(arg[i] - '0'); }
        if (ok){ for (int i = 0; i < 5; i++) g_lock[i] = nl[i]; g_nv_dirty = 1; }
    }
    else if (c == 'w'){
        /* the whole line is checked before anything is written: at least one word, every word a hex
         * value <= FFFF, nothing else on the line, every address writable (before, a bad token or a
         * missing word still answered OK and wrote part or none of the line) */
        static uint16_t wv[48]; uint32_t nw = 0;
        q = hexnum(arg, &b); if (q) q = hexnum(q, &a);
        if (!q || b > 3u) ok = 0;
        while (ok && *skip_sp(q)){
            q = hexnum(q, &v);
            if (!q || v > 0xFFFFu || nw >= 48u || (*q && *q != ' ')) ok = 0;
            else wv[nw++] = (uint16_t)v;
        }
        if (!nw) ok = 0;
        for (uint32_t i = 0; ok && i < nw; i++){
            uint32_t ai = a + i;
            if (b == 2u) ok = ai < g_tid_len;
            else if (bank_check((uint8_t)b, ai)) ok = 0;
            else if (b == 1u && ai == 1u && (wv[i] >> 11) > EPC_WORDS_MAX) ok = 0;   /* PC too long */
        }
        for (uint32_t i = 0; ok && i < nw; i++){
            if (b == 2u){ g_tid[a + i] = wv[i]; g_nv_dirty = 1; }
            else if (bank_write((uint8_t)b, a + i, wv[i])) ok = 0;
        }
    }
    else if (c == '?'){ out_s("d dump | r factory reset | w B A HHHH.. | l DDDDD | k 0/1 | f 0/1 | h 0/1 | v 0-2 log detail | x clear | x KIND ACTION [param count pct] | z TIDwords USERwords [RESwords 4-12 [EPCwords 0-31: EPC memory after the PC, 0 = PC length]] | p 0/1 [S1ms S23ms] | y ms security timeout | e CFG QT PSF RP | E HHHHHHHH HHHHHHHH EAS alarm code | o T2tpri | c ms carrier-loss = power loss | j us delayed-reply time | g N carrier floor (counts above idle) | a arm edge trace | a d dump it now | t self-test | s stats | save | L dump flash log (last 64 KB; L a all, L k N last N KB, L i chip info; SPI flash only) | L c clear it | L 0/1 flash log off/on | L v 0-2 flash log detail | L t N test lines | U i firmware/slots | U b/w/e firmware upload (tools/fwupdate.py) | U r reset | U p roll back | U d ST USB DFU | M gen2/6b protocol (M gen2 sniff: listen only, capture real tags' replies) | S d/a/e/i sniffer: dump last, dump next N [q|Q|a|r], ACK reply bits, info | B d/w/l/r/t ISO 18000-6B memory, locks, self-test\r\n"); }   /* then "OK ?" like any command */
    else ok = 0;
    log_begin(); log_s(ok ? "OK " : "ERR "); log_s(s); log_s("\r\n");
}
static void console_poll(void){
    int c;
    usb_pump();
    /* Each port assembles its own lines: with one shared buffer, noise on the UART's RX pin (no
     * adapter plugged in) was spliced into USB lines - "~~~" in the middle of a U w line, twice
     * in ~10 firmware uploads (2026-11-23). UART lines are limited to 95 characters (no U w). */
    while ((c = rx_get()) >= 0){
        if (c == 13) continue;
        if (c != 10 && (c < 32 || c > 126)) continue;   /* line noise (e.g. an unplugged UART): not a command */
        if (c == 10){
            g_uline[g_ull] = 0;
            if (g_ulovf) console_too_long(g_uline, sizeof g_uline - 1u);
            else if (g_ull){ console_line(g_uline); slow_done("console command"); }
            g_ull = 0; g_ulovf = 0;
        }
        else if (g_ull < sizeof g_uline - 1u) g_uline[g_ull++] = (char)c;
        else g_ulovf = 1;
    }
    while ((c = usb_getc()) >= 0){
        if (c == 13) continue;
        if (c != 10 && (c < 32 || c > 126)) continue;
        if (c == 10){
            g_line[g_ll] = 0;
            if (g_lovf) console_too_long(g_line, sizeof g_line - 1u);
            else if (g_ll){ console_line(g_line); slow_done("console command"); }
            g_ll = 0; g_lovf = 0;
        }
        else if (g_ll < sizeof g_line - 1u) g_line[g_ll++] = (char)c;
        else g_lovf = 1;
    }
    if (g_cmd){ char t[2] = { (char)g_cmd, 0 }; g_cmd = 0; console_line(t); }
}
COLD static void log_stats(void){
    log_begin();
    log_kv("STAT query=", g_nquery); log_kv(" qadj=", g_nqadj); log_kv(" por=", g_npor);
    log_kv(" tx=", g_txcount); log_kv(" epc=", g_nepc); log_kv(" flip=", g_nflip);
    log_kv(" ack_other=", g_nack - g_nmatch); log_kv(" late=", g_nlate);
    log_kv(" reqrn=", g_nreqrn); log_kv(" read=", g_nread); log_kv(" write=", g_nwrite);
    log_kv(" access=", g_naccess); log_kv(" lock=", g_nlock); log_kv(" kill=", g_nkill);
    log_kv(" custom=", g_ncustom); log_kv(" eas=", g_neas); log_kv(" select=", g_nselect); log_kv(" fdmax_us=", g_fd_max / CYC_US); log_kv(" dlog_us=", g_dlog_max / CYC_US);
    log_kv(" sel_us(bits/crc/match/total)=", g_sel_seg[0] / CYC_US); log_c('/'); log_u(g_sel_seg[1] / CYC_US);
    log_c('/'); log_u(g_sel_seg[2] / CYC_US); log_c('/'); log_u(g_sel_seg[3] / CYC_US); log_kv(" badcrc=", g_nbadcrc);
    log_kv(" badcrc5=", g_nbadcrc5); log_kv(" improper=", g_nimproper); log_kv(" t2expired=", g_nt2);
    log_kv(" calreuse=", g_ncal_reuse); log_kv(" calraise=", g_ncal_raise); log_kv(" faults=", g_nfault); log_kv(" overcapture=", g_novf); log_kv(" nvsaves=", g_nvsaves); log_kv(" nverr=", g_nverr);
    log_kv(" nvaborts=", g_nvaborts); log_kv(" nverase=", g_nverase);
    log_kv(" flog=", g_fl_on); log_kv(" fllvl=", g_fl_lvl); log_kv(" flpage=", g_fl_pg); log_kv(" floff=", g_fl_off);
    log_kv(" flwords=", g_flwords); log_kv(" flerase=", g_flerase); log_kv(" flaborts=", g_flaborts);
    log_kv(" flerr=", g_flerr); log_kv(" fldrop=", g_fldrop);
    log_kv(" logdrop=", g_logdrop); log_s(" rn_at_q0..4=");
    for (int i = 0; i < 5; i++){ log_u(g_rn_at_q[i]); log_c(i < 4 ? '/' : '\r'); }
    log_c('\n');
}

/* ---------------- vendor (custom) commands ----------------
 * Formats taken from frames the YRM100 (MagicRF M100) sends, CRC-checked, cross-checked with the
 * field lengths and the reader's own parameters; reply formats follow the standard's Write / Read
 * replies. Behaviour is emulated as state the console and GUI can see - not the analog side
 * (there is no real EAS alarm or backscatter-strength change).
 *   E000  Impinj Monza QT       R/W(1) Persist(1) RFU(2) Payload(16, not cover-coded) RN CRC = 68 bits
 *         read  -> immediate reply 0 | QT word | RN | CRC;  write -> delayed reply 0 | RN | CRC.
 *         QT_SR = bit 15, QT_MEM = bit 14. Persist=0 writes a volatile copy lost at power loss.
 *   E001  NXP ReadProtect       RN CRC = 48 bits       -> delayed reply; Read refused while set
 *   E002  NXP ResetReadProtect  Password(32, each half XOR the last Req_RN value) RN CRC = 80 bits
 *   E003  NXP ChangeEAS         EAS bit(1) RN CRC = 49 bits -> delayed reply; sets / clears PSF
 *   E007  NXP ChangeConfig      RFU(8) Data(16, XOR last Req_RN) RN CRC = 72 bits; toggles the
 *         config word bits that are 1 in Data -> delayed reply 0 | config word | RN | CRC
 *   E004  NXP EAS_Alarm         carries TRcal, 52 bits, framed at 55 intervals -> on_eas_alarm. */
static uint32_t custom_len(uint32_t code){
    switch (code){                        /* intervals = bits + 2 */
    case 0xE000u: return 70u;
    case 0xE001u: return 50u;
    case 0xE002u: return 82u;
    case 0xE003u: return 51u;
    case 0xE007u: return 74u;
    default: return 0u;                   /* unknown: logged raw when the frame ends */
    }
}
static uint32_t reply_ok_delayed(uint32_t ts){
    uint8_t rb[40]; size_t n = 0; put_bits(rb, &n, 0, 1); put_bits(rb, &n, g_handle, 16);
    return reply_with_crc(rb, n, ts, 1);
}
/* NXP EAS_Alarm (G2X datasheet 14.12.4, Tables 21-23): E004 | ~code 1FFB | DR | M(2) | TRext |
 * CRC-16, sent with a TRcal preamble and no handle. A tag with the EAS bit (PSF) set and a non-zero
 * access password answers from the ready state only, at the link the command asks for: a 0 header
 * and a fixed 64-bit alarm code. The datasheet does not give the code - it says the tag loads its
 * CRC-5 register with 01001b and backscatters the code, so the reader can check it with CRC-5.
 * The default 690AEC7CD215D8F9 is the code the MagicRF M100 (YRM100) firmware checks the reply
 * against (found in that module's firmware). It is the CRC-5
 * register's MSB sequence from that preset (x^5+x^3+1), starting 18 bits in.
 * Console "E HHHHHHHH HHHHHHHH" sets another (RAM only). */
static void eas_code_default(void){ g_eas_hi = 0x690AEC7Cu; g_eas_lo = 0xD215D8F9u; }
static uint8_t on_eas_alarm(const uint8_t *b, uint32_t ts){
    uint8_t dr = b[32], m = (uint8_t)bv(b, 33, 2), trext = b[35];
    uint8_t why = g_killed ? 1u : !g_nxp_psf ? 2u : !(g_reserved[2] | g_reserved[3]) ? 3u : (g_state != ST_READY) ? 4u : 0u;
    uint32_t off = 0;
    g_neas++;
    if (!why){
        link_learn(dr, m, trext, 55u);
        uint8_t rb[72]; size_t n = 0;
        put_bits(rb, &n, 0, 1); put_bits(rb, &n, g_eas_hi, 32); put_bits(rb, &n, g_eas_lo, 32);
        off = send_dyn(rb, n, ts, 0);
    }
    static const char *const wtxt[5] = { "", "killed", "EAS bit not set", "access password is zero", "not in the ready state" };
    ev_begin(); log_s("NXP EAS_Alarm DR="); log_u(dr); log_s(" M="); log_u(m); log_s(" TRext="); log_u(trext);
    if (why){ log_s(" ignored: "); log_s(wtxt[why]); }
    else { log_s(" -> alarm code "); log_h8(g_eas_hi); log_h8(g_eas_lo); log_s(" off_us="); log_u(off); }
    log_s("\r\n");
    return off != 0;
}
static uint8_t on_custom(const uint8_t *b, size_t nb, uint32_t ts){
    uint32_t code = bv(b, 0, 16), off = 0;
    if (g_state < ST_OPEN || bv(b, nb - 32u, 16) != g_handle) return 0;
    g_ncustom++;
    if (code == 0xE000u){                                   /* Impinj Monza QT */
        uint8_t wr = b[16], persist = b[17]; uint16_t pl = (uint16_t)bv(b, 20, 16);
        if (!wr){
            uint8_t rb[60]; size_t n = 0; put_bits(rb, &n, 0, 1);
            put_bits(rb, &n, g_qt_vol_valid ? g_qt_volatile : g_qt, 16); put_bits(rb, &n, g_handle, 16);
            off = reply_with_crc(rb, n, ts, 0);
        } else if (g_state != ST_SECURED){
            off = reply_error(0x04, ts, 1);
        } else {
            if (g_fa != FA_NOSTORE){
                if (persist){ g_qt = pl; g_qt_vol_valid = 0; g_nv_dirty = 1; }
                else { g_qt_volatile = pl; g_qt_vol_valid = 1; }
            }
            off = reply_ok_delayed(ts);
        }
        ev_begin(); log_s(wr ? "QT write " : "QT read"); if (wr) log_s(persist ? "persistent" : "volatile");
        log_s(" word="); log_h4(wr ? pl : (g_qt_vol_valid ? g_qt_volatile : g_qt)); log_s(" (SR=bit15 MEM=bit14) off_us="); log_u(off); log_s("\r\n");
    } else if (code == 0xE001u){                            /* NXP ReadProtect */
        if (g_state != ST_SECURED) off = reply_error(0x04, ts, 1);
        else { if (g_fa != FA_NOSTORE){ g_nxp_rp = 1; g_nv_dirty = 1; } off = reply_ok_delayed(ts); }
        ev_begin(); log_s("NXP ReadProtect set off_us="); log_u(off); log_s("\r\n");
    } else if (code == 0xE002u){                            /* NXP ResetReadProtect, password-gated */
        uint32_t pw = ((uint32_t)(bv(b, 16, 16) ^ g_cover) << 16) | (uint16_t)(bv(b, 32, 16) ^ g_cover);
        uint32_t want = ((uint32_t)g_reserved[2] << 16) | g_reserved[3];
        if (pw == want){ if (g_fa != FA_NOSTORE){ g_nxp_rp = 0; g_nv_dirty = 1; } off = reply_ok_delayed(ts); }
        ev_begin(); log_s("NXP ResetReadProtect password "); log_h8(pw); log_s(pw == want ? " ok" : " wrong (no reply)");
        log_s(" off_us="); log_u(off); log_s("\r\n");
        if (pw != want) return 0;
    } else if (code == 0xE003u){                            /* NXP ChangeEAS */
        if (g_state != ST_SECURED) off = reply_error(0x04, ts, 1);
        else { if (g_fa != FA_NOSTORE){ g_nxp_psf = b[16]; g_nv_dirty = 1; } off = reply_ok_delayed(ts); }
        ev_begin(); log_s("NXP ChangeEAS PSF="); log_u(b[16]); log_s(" off_us="); log_u(off); log_s("\r\n");
    } else if (code == 0xE007u){                            /* NXP ChangeConfig */
        uint16_t t = (uint16_t)(bv(b, 24, 16) ^ g_cover);
        if (g_state != ST_SECURED) off = reply_error(0x04, ts, 1);
        else {
            if (g_fa != FA_NOSTORE){ g_nxp_cfg ^= t; g_nv_dirty = 1; }
            uint8_t rb[60]; size_t n = 0; put_bits(rb, &n, 0, 1); put_bits(rb, &n, g_nxp_cfg, 16); put_bits(rb, &n, g_handle, 16);
            off = reply_with_crc(rb, n, ts, 1);
        }
        ev_begin(); log_s("NXP ChangeConfig toggle="); log_h4(t); log_s(" -> config="); log_h4(g_nxp_cfg);
        log_s(" off_us="); log_u(off); log_s("\r\n");
    }
    return off != 0;
}


/* ---------------- Gen2 sniffer (EXPERIMENTAL, branch experimental/sniffer) ----------------
 * "M gen2 sniff": the Gen2 receiver decodes the reader as usual, but the emulator never answers
 * (fire / send_dyn refuse). After each command a real tag answers - Query, QueryRep, QueryAdjust
 * (RN16), ACK (PC + EPC + CRC), Req_RN and Access (handle), Read (data) - the detector is recorded
 * at full rate in "fine" form (sample - carrier + 128, the carrier taken from the first samples of
 * T1) long enough for T1(max) plus that reply on the link the last Query set up (BLF from TRcal / DR,
 * FM0 or Miller, pilot). Reader edges that arrive meanwhile are queued and fed to rx_edge() afterwards,
 * so no command is lost. Decoding is done on the PC for now (tools/sniff_decode.py):
 *   S d          dump the last capture        S a N [q|a|r]  dump the next N captures (of one kind;
 *                RN16 captures the reader did not ACK - empty slots - are dropped, "S a N Q" keeps them)
 *   S e BITS     reply length assumed after an ACK (PC + EPC + CRC, default 128 = a 96-bit EPC)
 *   S i          sniffer counters
 * A real card's RN16 on this board: 4-8 % of the carrier, 10-20 x the noise (YRM100, 2026-11-23).
 * It may be discarded if it proves not useful with other readers. */
volatile uint8_t g_sniff = 0;
enum { SK_RN16 = 0, SK_EPC = 1, SK_ACC = 2 };
static const char *const sk_name[3] = { "rn16", "epc", "access" };
static uint8_t  sn_m = 0, sn_trext = 0, sn_have = 0;
static uint32_t sn_tpri = 0;                       /* 1 / BLF in TIM2 counts */
static uint32_t sn_epc_bits = 128u;
#define SN_EQ 128u
static uint32_t sn_eq[SN_EQ]; static uint8_t sn_eq_r = 0, sn_eq_w = 0;
/* the last capture */
static uint32_t sn_n = 0, sn_dec = 1, sn_ref = 0, sn_bits = 0, sn_cmd = 0, sn_t_ms = 0;
static uint8_t  sn_kind = 0, sn_cap_m = 0, sn_cap_trext = 0; static uint32_t sn_cap_tpri = 0;
static uint8_t  sn_dump_n = 0, sn_dump_kind = 0xFF, sn_pending = 0;
static uint16_t sn_ack_rn16 = 0; volatile uint32_t g_sn_acks = 0;
static uint32_t sn_cap_acks = 0;                  /* ACKs seen when the capture was taken */
static uint8_t  sn_all_slots = 0;                 /* "S a N Q": also dump RN16 slots the reader did not ACK */
volatile uint32_t g_sn_empty = 0;
volatile uint32_t g_sn_caps = 0, g_sn_queued = 0, g_sn_qlost = 0, g_sn_dumps = 0, g_sn_late = 0, g_sn_short = 0;
static uint32_t sn_edge_ts = 0, sn_late_ns = 0;
static uint8_t  sn_onebit = 0; static uint32_t sn_cap_ns = 0;  /* measured ns per ADC sample */                    /* the last capture is a 1-bit slice, 8 samples per byte */   /* last reader edge fed to rx_edge; how late the capture began */
static inline void sn_poll_edge(void){
    if (TIM2->SR & TIM_SR_CC1IF_Msk){
        uint32_t ts = TIM2->CCR1;
        uint8_t nw = (uint8_t)((sn_eq_w + 1u) % SN_EQ);
        if (nw != sn_eq_r){ sn_eq[sn_eq_w] = ts; sn_eq_w = nw; g_sn_queued++; } else g_sn_qlost++;
    }
}
static inline uint32_t sn_sample(void){
    while (!(ADC1->ISR & ADC_ISR_EOC)) sn_poll_edge();
    return (uint16_t)ADC1->DR;
}
/* Record T1(max) + `bits` reply bits (preamble / pilot added) for reply kind `kind`. */
static void sniff_capture(uint8_t kind, uint32_t bits, uint32_t cmd){
    if (!sn_have || sn_pending) return;                     /* no link yet / last one not dumped */
    uint32_t bitc = sn_m ? sn_m * sn_tpri : sn_tpri;        /* one bit, TIM2 counts (Miller: M cycles) */
    uint32_t pre = sn_m ? ((sn_trext ? 16u : 4u) + 6u) : ((sn_trext ? 12u : 0u) + 6u);
    uint32_t rt = rtcal_est(), t1 = (rt > 10u * sn_tpri) ? rt : 10u * sn_tpri;
    uint32_t dur = t1 + t1 / 5u + (pre + bits + 2u) * bitc + 20u * CYC_US;   /* TIM2 counts */
    uint32_t per = ADC_SAMPLE_NS * CYC_US / 1000u;          /* counts per ADC sample (76) */
    uint32_t dec = (dur + per * SCRATCH_N - 1u) / (per * SCRATCH_N);
    if (dec < 1u) dec = 1u;
    if (dec > 16u) dec = 16u;
    /* fewer than 4 samples per subcarrier half-period (long Miller replies): store a 1-bit slice at full
     * rate instead - the sample against a running mean over ~2 subcarrier cycles - 8 x the length */
    uint8_t onebit = (sn_tpri / 2u) < 4u * per * dec;
    if (onebit) dec = 1u;
    uint32_t cap = onebit ? 8u * SCRATCH_N : SCRATCH_N;
    uint32_t n = dur / (per * dec); if (n > cap) n = cap;
    /* 1-bit: each sample against a CENTRED moving average over 2 subcarrier cycles - the subcarrier
     * averages out and the carrier's sag after the command cancels (a trailing mean lagged it by a few
     * counts and buried weak replies) */
    uint32_t W = (2u * sn_tpri + per / 2u) / per; if (W < 4u) W = 4u; if (W > 62u) W = 62u; W &= ~1u;
    /* the command was decoded from edges queued during an earlier capture: its reply is already over */
    uint32_t late = TIM2->CNT - sn_edge_ts;
    if (late > t1 / 2u){ g_sn_late++; return; }
    scratch_taken();
    /* no reply edge by T1(max) + the preamble: an empty slot - stop there, so the next command is live */
    uint32_t chk = (t1 + t1 / 5u + (pre + 2u) * bitc) / (per * dec);
    uint32_t k = dec >= 3u ? 1u : 3u / dec;                 /* samples over which a reply edge rises */
    uint32_t big = 0;
    uint32_t ref = 0;
    for (uint32_t i = 0; i < 32u; i++) ref += sn_sample();  /* the carrier, early in T1 */
    uint32_t t_cap0 = TIM2->CNT;                            /* capture time / samples = real sample period */
    ref /= 32u;
    if (onebit){
        static uint16_t ring[64];
        int32_t sum = (int32_t)(ref * W); uint8_t acc = 0;
        /* empty slot test, a compare per sample (the loop has 76 cycles; an autocorrelation overran the
         * ADC): runs of the slice about half a subcarrier period long - a pilot tone gives nearly only
         * those, noise mostly 1-2 sample runs - whatever the amplitude */
        uint32_t hbs = (sn_tpri / 2u + per / 2u) / per, rlo = hbs - (hbs + 2u) / 4u, rhi = hbs + (hbs + 2u) / 4u;
        uint32_t run = 0, good = 0, runs = 0; uint8_t last = 0;
        for (uint32_t j = 0; j < 64u; j++) ring[j] = (uint16_t)ref;
        for (uint32_t i = 0; i < n; i++){
            int32_t s = (int32_t)sn_sample();
            sum += s - (int32_t)ring[(i - W) & 63u];
            ring[i & 63u] = (uint16_t)s;
            int32_t c = (int32_t)ring[(i - W / 2u) & 63u] * (int32_t)W;   /* the centre sample, x W */
            acc = (uint8_t)((acc << 1) | (c > sum));
            if ((i & 7u) == 7u) SCRATCH[i >> 3] = acc;
            if (i <= chk){
                uint8_t b = acc & 1u;
                if (b == last) run++;
                else { runs++; good += (run >= rlo && run <= rhi); run = 1; last = b; }
                if (i == chk && kind == SK_RN16 && (good < 20u || 2u * good < runs)){ n = i + 1u; g_sn_short++; break; }
            }
        }
        if (n & 7u) SCRATCH[n >> 3] = (uint8_t)(acc << (8u - (n & 7u)));
    }
    else for (uint32_t i = 0; i < n; i++){
        uint32_t s = 0;
        for (uint32_t j = 0; j < dec; j++) s += sn_sample();
        int32_t d = ((int32_t)(s / dec) - (int32_t)ref) / 2 + 128;   /* half scale: +-256 counts (the carrier
                                                                       still recovers from the command early in T1) */
        SCRATCH[i] = (uint8_t)(d < 0 ? 0 : d > 255 ? 255 : d);
        if (i >= k && i <= chk){            /* largest step so far, one sample at a time: a scan at chk
                                              * took ~50 us and the ADC overran, losing samples */
            int32_t e = (int32_t)SCRATCH[i] - (int32_t)SCRATCH[i - k];
            if (e < 0) e = -e;
            if ((uint32_t)e > big) big = (uint32_t)e;
            if (i == chk && kind == SK_RN16 && big < 5u){ n = i + 1u; g_sn_short++; break; }
        }
    }
    sn_late_ns = late * 1000u / CYC_US; sn_cap_ns = (TIM2->CNT - t_cap0) / CYC_US * 1000u / (n * dec + (n == 0u));
    sn_n = n; sn_dec = dec; sn_ref = ref; sn_onebit = onebit; sn_bits = bits; sn_kind = kind; sn_cmd = cmd;
    sn_cap_m = sn_m; sn_cap_trext = sn_trext; sn_cap_tpri = sn_tpri; clock_update(); sn_t_ms = g_ms;
    g_sn_caps++; sn_cap_acks = g_sn_acks;
    if (sn_dump_n && (sn_dump_kind == 0xFF || sn_dump_kind == kind)) sn_pending = 1;
}
static void sniff_dump(void){
    out_s("SNIFFCAP kind="); out_s(sk_name[sn_kind]); out_s(" cmd="); out_u(sn_cmd);
    out_s(" n="); out_u(sn_n); out_s(" dec="); out_u(sn_dec); out_s(" ns="); out_u(ADC_SAMPLE_NS * sn_dec);
    out_s(" ref="); out_u(sn_ref); out_s(" idle="); out_u(g_idle); out_s(" late_ns="); out_u(sn_late_ns); out_s(" real_ns="); out_u(sn_cap_ns);
    out_s(sn_onebit ? " fmt=bits m=" : " scale=2 m="); out_u(sn_cap_m); out_s(" trext="); out_u(sn_cap_trext);
    out_s(" tpri_ns="); out_u(sn_cap_tpri * 1000u / CYC_US); out_s(" bits="); out_u(sn_bits); out_s(" ms="); out_u(sn_t_ms);
    out_s(" ack_rn16="); out_c("0123456789ABCDEF"[(sn_ack_rn16 >> 12) & 15u]); out_c("0123456789ABCDEF"[(sn_ack_rn16 >> 8) & 15u]);
    out_c("0123456789ABCDEF"[(sn_ack_rn16 >> 4) & 15u]); out_c("0123456789ABCDEF"[sn_ack_rn16 & 15u]); out_s(" acks="); out_u(g_sn_acks);
    for (uint32_t i = 0, nb = sn_onebit ? (sn_n + 7u) / 8u : sn_n; i < nb; i++){
        if (!(i & 63u)) out_s("\r\n");
        out_c("0123456789ABCDEF"[SCRATCH[i] >> 4]); out_c("0123456789ABCDEF"[SCRATCH[i] & 15u]);
    }
    out_s("\r\nSNIFFCAP_END\r\n");
    g_sn_dumps++;
}
/* Main loop, quiet air: dump a capture that is waiting. */
static void sniff_service(void){
    if (!sn_pending) return;
    /* an RN16: wait (up to 5 ms) for the reader's ACK, so the dump can show the RN16 it echoed - dumping
     * at once ran into that ACK and lost it */
    clock_update();
    if (sn_kind == SK_RN16 && g_sn_acks == sn_cap_acks){
        if (g_ms - sn_t_ms < 5u) return;
        if (!sn_all_slots){ sn_pending = 0; g_sn_empty++; return; }   /* no ACK: an empty slot - dropped */
    }
    sniff_dump();
    sn_pending = 0;
    if (sn_dump_n && --sn_dump_n == 0) sn_dump_kind = 0xFF;
}

/* ---- READER log lines: the access commands a reader sends to a real tag, decoded ----
 * Only verified values are shown: the reader's frame passed its CRC-16, and a value the reader sent
 * cover-coded (Access / Kill password halves, Write data) is shown only when the real tag's reply to
 * the Req_RN before it (the cover RN16) was decoded here with a good CRC-16 - otherwise the line is
 * dropped (counted in S i dropped=). A Read shows the data when the tag's reply decoded, too. */
volatile uint32_t g_sn_dropped = 0, g_sn_rxok = 0, g_sn_rxfail = 0;
static uint16_t sn_cover = 0, sn_cur_handle = 0;
static uint8_t  sn_cover_ok = 0, sn_acc_n = 0, sn_kill_n = 0, sn_hi_ok = 0;
static uint16_t sn_hi = 0;
#define SN_L_N 4096u
static uint8_t  sn_Lb[SN_L_N / 8u];       /* half-period levels of the last capture, 1 bit each */
#define SNL(i) ((uint8_t)((sn_Lb[(i) >> 3] >> ((i) & 7u)) & 1u))
static inline void snl_put(uint32_t i, uint8_t v){ if (v) sn_Lb[i >> 3] |= (uint8_t)(1u << (i & 7u)); else sn_Lb[i >> 3] &= (uint8_t)~(1u << (i & 7u)); }
static inline uint8_t sn_bit(uint32_t i){ return (uint8_t)((SCRATCH[i >> 3] >> (7u - (i & 7u))) & 1u); }
/* Last capture -> half-period levels in sn_L (as tools/sniff_decode.py: slice against a centred
 * average over ~2 bits, drop glitches under 0.4 half-period, round the intervals). Returns the count. */
static uint32_t sn_halfbits(void){
    uint32_t per = ADC_SAMPLE_NS * CYC_US / 1000u;
    uint32_t hb16 = (sn_cap_tpri * 8u) / (per * sn_dec);    /* samples per half-period, x16 */
    if (hb16 < 24u) return 0;
    uint32_t n = sn_n, nl = 0, glitch = hb16 * 2u / 5u;     /* 0.4 half-period, x16 */
    int32_t last = -1, pend = -1; uint8_t cur = 0, prev = 0, s;
    if (!sn_onebit) for (uint32_t i = 21u; i < n; i++){                 /* the reader's next command */
        if (!(i & 3u)) sn_poll_edge();
        if (SCRATCH[i] <= 18u){ n = i; break; }
    }
    uint32_t W = (hb16 * 4u + 8u) / 16u, h, a = 0, b = 0; int32_t sum = 0;
    if (W < 4u) W = 4u;
    h = W / 2u;
    for (uint32_t i = 0; i < n; i++){
        if (sn_onebit) s = sn_bit(i);
        else {
            uint32_t na = i > h ? i - h : 0u, nb = i + h + 1u < n ? i + h + 1u : n;
            while (b < nb) sum += SCRATCH[b++];
            while (a < na) sum -= SCRATCH[a++];
            s = (int32_t)SCRATCH[i] * (int32_t)(b - a) > sum;
        }
        sn_poll_edge();                     /* every sample: reader edges can come every ~6 us and the
                                             * timer holds one - polling every 32 lost the next command */
        if (i == 0){ prev = s; continue; }
        if (s == prev) continue;
        prev = s;
        if (pend >= 0 && ((int32_t)i - pend) * 16 < (int32_t)glitch){ pend = -1; continue; }   /* glitch */
        if (pend >= 0){
            if (last >= 0){
                uint32_t m = ((uint32_t)(pend - last) * 16u + hb16 / 2u) / hb16;
                if (m < 1u) m = 1u;
                if (nl + m >= SN_L_N) return 0;
                while (m--) snl_put(nl++, cur);
                cur ^= 1u;
            }
            last = pend;
        }
        pend = (int32_t)i;
    }
    if (pend >= 0 && last >= 0){
        uint32_t m = ((uint32_t)(pend - last) * 16u + hb16 / 2u) / hb16;
        if (m < 1u) m = 1u;
        if (nl + m >= SN_L_N) return 0;
        while (m--) snl_put(nl++, cur);
        cur ^= 1u;
    }
    if (nl < SN_L_N) snl_put(nl++, cur);
    return nl;
}
/* FM0: the first start with the preamble (1 0 1 0 v 1) whose next `nb` bits pass CRC-16. */
static uint8_t sn_fm0(uint32_t nl, uint8_t *bits, uint32_t nb){
    for (uint32_t s = 0; s + 12u < nl; s++){
        sn_poll_edge();
        if (!(SNL(s) == SNL(s+1) && SNL(s+2) != SNL(s+3) && SNL(s+4) == SNL(s+5) && SNL(s+6) != SNL(s+7) && SNL(s+8) == SNL(s+9) && SNL(s+10) == SNL(s+11)))
            continue;
        if (!(SNL(s+1) != SNL(s+2) && SNL(s+3) != SNL(s+4) && SNL(s+5) != SNL(s+6) && SNL(s+7) == SNL(s+8) && SNL(s+9) != SNL(s+10)))
            continue;
        uint32_t k = 0, i = s + 12u; uint8_t pv = SNL(s+11);
        while (k < nb && i + 1u < nl){
            sn_poll_edge();
            if (SNL(i) == pv) break;
            bits[k++] = (uint8_t)(SNL(i) == SNL(i+1)); pv = SNL(i+1); i += 2u;
        }
        if (k == nb && crc16_bits(bits, nb) == 0x1D0Fu) return 1;
    }
    return 0;
}
/* Miller-M: after two plain pilot bits, the preamble 0 1 0 1 1 1, then `nb` bits passing CRC-16. */
#define SN_INV(p) ((p) && SNL((p) - 1u) == SNL(p))        /* position 0: no inversion */
static uint8_t sn_miller(uint32_t nl, uint32_t M, uint8_t *bits, uint32_t nb){
    uint32_t B = 2u * M;
    for (uint32_t s = 2u * B; s + 6u * B < nl; s++){
        sn_poll_edge();
        uint8_t ok = 1;
        for (uint32_t p = s - 2u * B; p < s && ok; p++) if (SN_INV(p)) ok = 0;
        if (!ok) continue;
        uint8_t prv = 1; uint32_t k = 0;
        for (uint32_t j = 0; ; j++){
            uint32_t b = s + B * j;
            sn_poll_edge();
            if (b + B > nl) break;
            uint8_t mid = (uint8_t)SN_INV(b + M), oth = 0;
            for (uint32_t p = b + 1u; p < b + B; p++) if (p != b + M && SN_INV(p)){ oth = 1; break; }
            if (oth) break;
            if (j < 6u){
                if (mid != ((0x17u >> (5u - j)) & 1u)){ ok = 0; break; }   /* 0 1 0 1 1 1 */
                prv = mid;
                continue;
            }
            if ((uint8_t)SN_INV(b) != (uint8_t)(prv == 0 && mid == 0)) break;
            bits[k++] = mid; prv = mid;
            if (k == nb) break;
        }
        if (ok && k == nb && crc16_bits(bits, nb) == 0x1D0Fu) return 1;
    }
    return 0;
}
/* Decode the last capture as an `nb`-bit reply (CRC included) on the capture's link. */
static uint8_t sn_decode(uint8_t *bits, uint32_t nb){
    uint32_t nl = sn_halfbits();
    if (nl < 24u) return 0;
    return sn_cap_m ? sn_miller(nl, sn_cap_m, bits, nb) : sn_fm0(nl, bits, nb);
}
static const char *const sn_bank[4] = { "reserved", "epc", "tid", "user" };
static void sn_hdr(const char *what){ ev_begin(); log_s("READER "); log_s(what); }
static void sn_handle_seen(uint16_t h){
    if (h != sn_cur_handle){ sn_cur_handle = h; sn_acc_n = sn_kill_n = 0; sn_hi_ok = 0; }
}
/* An access command decoded in sniff mode (CRC already checked). */
static uint16_t g_sn_acc[8];             /* access commands seen, C1..C8 */
static void sniff_access(const uint8_t *b, size_t nb, uint32_t acode){
    uint8_t *rb = g_rbits;
    if (acode >= 0xC1u && acode <= 0xC8u) g_sn_acc[acode - 0xC1u]++;                  /* free in sniff mode: the emulator sends nothing */
    uint32_t caps0 = g_sn_caps;
    if (acode == 0xC1u){                    /* Req_RN: the tag answers RN16 + CRC */
        uint16_t rn = (uint16_t)bv(b, 8, 16);
        sniff_capture(SK_ACC, 32u, acode);
        uint8_t ok = g_sn_caps != caps0 && sn_decode(rb, 32u);
        if (ok) g_sn_rxok++; else g_sn_rxfail++;
        if (rn == sn_ack_rn16){             /* the first Req_RN after the ACK: the reply is the handle */
            sn_cover_ok = 0;
            if (ok) sn_handle_seen((uint16_t)bv(rb, 0, 16));
        } else {                            /* with the handle: the reply is the next cover RN16 */
            sn_handle_seen(rn);
            sn_cover_ok = ok; sn_cover = ok ? (uint16_t)bv(rb, 0, 16) : 0u;
        }
        return;
    }
    if (acode == 0xC6u || acode == 0xC4u){  /* Access / Kill: a password half, cover-coded, two steps */
        uint8_t kill = acode == 0xC4u;
        uint16_t h = (uint16_t)bv(b, kill ? 27u : 24u, 16);
        sn_handle_seen(h);
        uint8_t step = (uint8_t)((kill ? sn_kill_n++ : sn_acc_n++) & 1u);
        if (kill) sn_acc_n = 0; else sn_kill_n = 0;
        uint16_t half = (uint16_t)(bv(b, 8, 16) ^ sn_cover);
        uint8_t ok = sn_cover_ok;
        sn_cover_ok = 0;                    /* one use per Req_RN */
        /* the Access reply is only captured when access dumps were asked for: capturing it made the
         * next Req_RN late, its reply (the cover for the second half) was missed and the line dropped */
        if (!kill && sn_dump_n && (sn_dump_kind == SK_ACC || sn_dump_kind == 0xFF)) sniff_capture(SK_ACC, 32u, acode);
        if (!step){ sn_hi = half; sn_hi_ok = ok; return; }
        if (!(ok && sn_hi_ok)){ g_sn_dropped++; sn_hi_ok = 0; return; }
        sn_hdr(kill ? "KILL password " : "ACCESS password "); log_h4(sn_hi); log_h4(half);
        log_s(" handle="); log_h4(h); log_s("\r\n");
        sn_hi_ok = 0;
        return;
    }
    if (acode == 0xC5u){                    /* Lock: mask / action, 2 bits per field */
        static const char *const fld[5] = { "kill", "access", "epc", "tid", "user" };
        static const char *const act[4] = { "unlock", "permaunlock", "lock", "permalock" };
        uint32_t mask = bv(b, 8, 10), action = bv(b, 18, 10);
        sn_handle_seen((uint16_t)bv(b, 28, 16));
        sn_hdr("LOCK");
        for (int f = 0; f < 5; f++){
            int sh = 8 - 2 * f;
            if (!((mask >> sh) & 3u)) continue;
            log_c(' '); log_s(fld[f]); log_c('=');
            log_s(((mask >> sh) & 3u) == 3u ? act[(action >> sh) & 3u] :
                  ((mask >> sh) & 2u) ? (((action >> sh) & 2u) ? "lock" : "unlock") :
                                        (((action >> sh) & 1u) ? "perma" : "not-perma"));
        }
        log_s(" (mask="); log_h4(mask); log_s(" action="); log_h4(action); log_s(")\r\n");
        return;
    }
    /* Read / Write / BlockWrite / BlockErase: MemBank(2) | WordPtr (EBV) | ... */
    if (acode < 0xC2u || acode > 0xC8u || acode == 0xC4u || acode == 0xC5u || acode == 0xC6u) return;
    uint8_t bank = (uint8_t)bv(b, 8, 2); uint32_t ptr = 0, pos = 10u;
    for (uint8_t ext = 1, k = 0; ext && k < 4u; k++){ ext = b[pos]; ptr = (ptr << 7) | bv(b, pos + 1u, 7); pos += 8u; }
    if (acode == 0xC3u){                    /* Write: data cover-coded */
        uint16_t w = (uint16_t)(bv(b, pos, 16) ^ sn_cover);
        uint8_t ok = sn_cover_ok;
        sn_cover_ok = 0;
        sn_handle_seen((uint16_t)bv(b, pos + 16u, 16));
        if (!ok){ g_sn_dropped++; return; }
        sn_hdr("WRITE bank="); log_s(sn_bank[bank]); log_s(" ptr="); log_u(ptr); log_s(" data="); log_h4(w); log_s("\r\n");
        return;
    }
    uint32_t cnt = bv(b, pos, 8);
    if (acode == 0xC2u){                    /* Read: decode the tag's reply for the data */
        uint16_t h = (uint16_t)bv(b, pos + 8u, 16);
        sn_handle_seen(h);
        uint32_t want = (cnt && cnt <= 16u) ? 1u + 16u * cnt + 32u : 0u;
        sniff_capture(SK_ACC, want ? want : 1u + 16u * 8u + 32u, acode);
        uint8_t got = 0;                    /* 1 data, 2 error code */
        if (g_sn_caps != caps0){
            if (want && sn_decode(rb, want) && !rb[0] && (uint16_t)bv(rb, want - 32u, 16) == h) got = 1;
            else if (sn_decode(rb, 41u) && rb[0] && (uint16_t)bv(rb, 9, 16) == h) got = 2;
        }
        if (got) g_sn_rxok++; else g_sn_rxfail++;
        sn_hdr("READ bank="); log_s(sn_bank[bank]); log_s(" ptr="); log_u(ptr); log_s(" cnt="); log_u(cnt);
        if (got == 1){ log_s(" data="); for (uint32_t i = 0; i < cnt; i++) log_h4(bv(rb, 1u + 16u * i, 16)); }
        else if (got == 2){                 /* one byte: two hex digits, as in console_sniffer.md */
            uint32_t e = bv(rb, 1, 8);
            log_s(" -> tag error "); log_c("0123456789ABCDEF"[e >> 4]); log_c("0123456789ABCDEF"[e & 15u]);
        }
        log_s("\r\n");
        return;
    }
    /* BlockWrite (data not cover-coded) / BlockErase */
    uint8_t erase = acode == 0xC8u;
    if (!erase && pos + 8u + 16u * cnt + 32u > nb) return;
    sn_handle_seen((uint16_t)bv(b, pos + 8u + (erase ? 0u : 16u * cnt), 16));
    sn_hdr(erase ? "BLOCKERASE bank=" : "BLOCKWRITE bank="); log_s(sn_bank[bank]); log_s(" ptr="); log_u(ptr);
    log_s(" cnt="); log_u(cnt);
    if (!erase){ log_s(" data="); for (uint32_t i = 0; i < cnt && i < 16u; i++) log_h4(bv(b, pos + 8u + 16u * i, 16)); }
    log_s("\r\n");
}
/* A decoded reader command in sniff mode (instead of the emulator's handler). */
static uint8_t sniff_cmd(uint8_t kind, const gen2_cmd_t *c, uint32_t acode){
    if (c && c->type == CMD_QUERY){
        sn_m = c->m ? (uint8_t)(1u << c->m) : 0u; sn_trext = c->trext;
        sn_tpri = 2u * (arr_from_trcal(g_iv[2], c->dr) + 1u); sn_have = 1;
    }
    if (kind == SK_RN16){
        /* a new slot before any ACK: the waiting RN16 capture was an empty slot - drop it and take
         * this one, so the slot the card answers in (Q > 0) is the one captured */
        if (sn_pending && sn_kind == SK_RN16 && !sn_all_slots && g_sn_acks == sn_cap_acks){ sn_pending = 0; g_sn_empty++; }
        sniff_capture(SK_RN16, 16u, c ? (uint32_t)c->type : 0u);
    }
    else if (kind == SK_EPC){
        sniff_capture(SK_EPC, sn_epc_bits, (uint32_t)CMD_ACK);
        sn_ack_rn16 = c->rn16; g_sn_acks++;              /* the RN16 the reader received, echoed */
        sn_cover_ok = 0; sn_hi_ok = 0; sn_acc_n = sn_kill_n = 0;
    }
    else {
        uint32_t b = (acode == 0xC2u) ? 1u + 16u * 8u + 32u : 32u;     /* Read: up to 8 words shown */
        if (acode == 0xC1u || acode == 0xC2u || acode == 0xC6u) sniff_capture(SK_ACC, b, acode);
    }
    return 0;                                                   /* the emulator sent nothing */
}
/* S ...: 1 = handled */
static uint8_t sniff_console(const char *arg){
    char c = *arg; const char *q = skip_sp(arg + (c ? 1 : 0)); uint32_t v;
    if (c == 'd'){ if (g_sn_caps) sniff_dump(); else out_s("SNIFFCAP none\r\n"); return 1; }
    if (c == 'i'){
        log_begin(); log_s("SNIFF on="); log_u(g_sniff); log_s(" link="); log_u(sn_have); log_s(" m="); log_u(sn_m);
        log_s(" trext="); log_u(sn_trext); log_s(" blf_hz="); log_u(sn_tpri ? 170000000u / sn_tpri : 0u);
        log_s(" caps="); log_u(g_sn_caps); log_s(" dumps="); log_u(g_sn_dumps); log_s(" queued_edges="); log_u(g_sn_queued);
        log_s(" lost_edges="); log_u(g_sn_qlost); log_s(" empty_slots="); log_u(g_sn_empty);
        log_s(" late_skipped="); log_u(g_sn_late); log_s(" ended_early="); log_u(g_sn_short);
        log_s(" replies_ok="); log_u(g_sn_rxok); log_s(" replies_failed="); log_u(g_sn_rxfail); log_s(" dropped="); log_u(g_sn_dropped);
        log_s(" acc_c1..c8="); for (int k = 0; k < 8; k++){ log_u(g_sn_acc[k]); log_c(k < 7 ? '/' : ' '); } log_s(" epc_bits="); log_u(sn_epc_bits); log_s(" pending="); log_u(sn_dump_n);
        log_s("\r\n"); return 1;
    }
    uint8_t ok = 1;
    if (c == 'a'){
        const char *p = decnum(q, &v);
        if (!p || v > 50u) ok = 0;
        else {
            sn_dump_n = (uint8_t)v; sn_pending = 0; p = skip_sp(p);
            sn_dump_kind = (*p == 'q' || *p == 'Q') ? SK_RN16 : (*p == 'a') ? SK_EPC : (*p == 'r') ? SK_ACC : 0xFF;
            sn_all_slots = (*p == 'Q');
        }
    }
    else if (c == 'e'){ if (decnum(q, &v) && v >= 16u && v <= 528u) sn_epc_bits = v; else ok = 0; }
    else return 0;
    log_begin(); log_s(ok ? "OK S " : "ERR S "); log_s(arg); log_s("\r\n");
    return 1;
}

/* ---------------- receiver: one captured edge at a time ----------------
 * State lives here (not in main) so the self-test can feed synthetic edges through exactly
 * the code the comparator feeds. */
static uint32_t rx_n = 0;                /* intervals collected in the current frame */
static uint32_t rx_last = 0;             /* timestamp of the previous edge */
static uint32_t rx_idle_t = 0;           /* timestamp of the last edge (or the end of our reply) */
static uint32_t rx_expect = 0, rx_acode = 0;   /* access command: interval count when complete, and its code */
static uint32_t g_lost_n = 0, g_lost_ms = 0;  /* edges lost since the last EDGE LOST line */
static uint16_t g_lost_rxn = 0; static uint8_t g_lost_cal = 0;
static uint8_t lost_log_flush(void){
    if (!g_lost_n) return 0;
    g_stamp_ms = g_lost_ms ? g_lost_ms : 1u;
    ev_begin(); log_s("EDGE LOST"); if (g_lost_n > 1u){ log_s(" x"); log_u(g_lost_n); }
    log_s(": last slow step "); log_s(g_slow); log_s(" ended "); log_u(g_lost_ms - g_slow_at);
    log_s(" ms before, rx_n="); log_u(g_lost_rxn); log_s(g_lost_cal ? " (receiving)\r\n" : " (waiting for carrier)\r\n");
    g_lost_n = 0;
    return 1;
}
/* One deferred log line (lost edges, Select, unrecognised frame), and only with no edge waiting:
 * a line takes ~10-20 us, and printing several at once in a reader's Select -> Query pause made
 * the Query lose an edge - whose own lines then hit the next pause (FM-5XX, every round). */
static uint8_t deferred_log_one(void){
    if (TIM2->SR & TIM_SR_CC1IF_Msk) return 0;
    uint32_t t0 = TIM2->CNT;
    uint8_t did = lost_log_flush() || sel_log_flush() || unk_log_flush();
    t0 = TIM2->CNT - t0; if (did && t0 > g_dlog_max) g_dlog_max = t0;
    return did;
}
static uint8_t  rx_seen = 0;             /* an edge has been seen since our last reply */
static uint8_t  rx_por_done = 1;         /* power-loss reset already taken for this idle period */
static uint8_t  rx_bw_pending = 0;       /* BlockWrite seen: its length depends on WordCount */
static uint8_t  rx_e0_pending = 0;       /* first byte E0h: a 16-bit custom command code follows */
static uint8_t  rx_sync = 0;             /* a frame-start gap has been seen since (re)calibration */

/* Carrier just came back. `quiet`: no edge arrived while the tag looked at it, so the first
 * edge will be the delimiter of the reader's first command and starts a frame by itself - with
 * no edge before it there is no frame-start gap to wait for, and waiting for one dropped the
 * first Query of every round the YRM100 opened from carrier-off. Otherwise the reader is already
 * mid-command: wait for the next gap. */
static void rx_wake(uint8_t quiet){
    rx_seen = 0; rx_n = 0; rx_idle_t = TIM2->CNT; rx_sync = quiet; rx_expect = 0; rx_bw_pending = 0; rx_e0_pending = 0;
}
static void rx_edge(uint32_t ts){
    if (rx_por_done && g_power_check && !g_on_seen){ clock_update(); g_on_at = g_ms; g_on_seen = 1; }  /* carrier back */
    rx_idle_t = ts; rx_por_done = 0;
    g_t2_armed = 0;                                     /* the reader answered (or is answering) in time */
    if (!rx_seen){                                     /* first edge after our own reply */
        rx_seen = 1; rx_last = ts; trace(TR_RESYNC); trace_iv(ts - g_txend);   /* marker + T2 */
        if (g_have_link && !g_prep_ok) prep_reply();
        return;
    }
    uint32_t d = ts - rx_last; rx_last = ts;
    trace_iv(d);
    /* Chatter filter: RTcal/5 once this frame's RTcal is in, 3us before that - taken from
     * the frame itself so a slow link's threshold never eats a fast link's symbols. */
    if (d < ((rx_n >= 2u) ? g_iv[1] / 5u : g_glitch)) return;
    /* A long interval in the third slot of a frame is TRcal (at most 3 x RTcal), not a
     * gap - this is how a Query on a slower link than the rx_last one still gets in. */
    uint8_t is_trcal = (rx_n == 2u && d > g_iv[1] && d <= 3u * g_iv[1] + g_iv[1] / 4u);
    /* Also a frame break: an interval longer than this frame's own symbols allow. Past the
     * preamble every PIE symbol is at most RTcal long, so 2 x RTcal is a gap whatever g_gap_min
     * says; in the TRcal slot the limit is the 3.25 x RTcal above. The LJYZN-105 (Tari 6.25us,
     * RTcal ~17.5us) sends its Query 89.8us after a Select: under the 118us default, so the Query
     * was swallowed into the Select frame and every round after a Select was lost. */
    uint32_t sym_max = (rx_n >= 3u) ? 2u * g_iv[1] : (rx_n == 2u) ? 3u * g_iv[1] + g_iv[1] / 4u : 0u;
    uint8_t long_iv = (sym_max && d > sym_max);
    if ((d > g_gap_min && !is_trcal) || long_iv){   /* delimiter: flush previous, start fresh */
        if (rx_n >= 3){
            uint32_t t0 = TIM2->CNT; frame_done(rx_n); t0 = TIM2->CNT - t0;
            if (t0 > g_fd_max) g_fd_max = t0;
        }
        rx_n = 0; rx_sync = 1;
        /* Next edge is >=25us away and one pending capture is held in CCR1, so there is
         * room here to pre-encode the next RN16. */
        if (g_have_link && !g_prep_ok) prep_reply();
        return;
    }
    if (!rx_sync) return;                            /* woke up mid-frame: wait for a frame start */
    if (rx_n < MAXSYM) g_iv[rx_n++] = d;
    /* Follow a possible Select bit by bit (see sel_bit): data starts at interval 2 when there is
     * no TRcal, with the same pivot frame_bits() uses. */
    if (rx_n == 3u){ if (g_iv[2] <= g_iv[1]){ sel_start(rtcal_est() / 2u); sel_bit(g_iv[2]); } else rs.on = 0; }
    else if (rx_n > 3u && rs.on) sel_bit(d);

    /* Commands are framed by symbol count so the reply can start inside T1 (a trailing-gap
     * timeout would be too late). Between here and the reply: no printing.
     *   Query       delimiter, data-0, RTcal, TRcal, 22 bits -> 25 intervals
     *   QueryRep    delimiter, data-0, RTcal,         4 bits ->  6   (prefix 00)
     *   NAK                                           8 bits -> 10   (11000000)
     *   QueryAdjust                                   9 bits -> 11   (prefix 1001)
     *   ACK                                          18 bits -> 20   (prefix 01)
     *   Req_RN                                       40 bits -> 42   (11000001)
     *   Read  (1-byte WordPtr)                       58 bits -> 60   (11000010)
     *   Write (1-byte WordPtr)                       66 bits -> 68   (11000011)
     *   Kill                                         59 bits -> 61   (11000100)
     *   Lock                                         60 bits -> 62   (11000101)
     *   Access                                       56 bits -> 58   (11000110)
     *   BlockWrite (1-byte WordPtr)        58 + 16*count bits        (11000111)
     *   BlockErase (1-byte WordPtr)                  58 bits -> 60   (11001000)
     *   custom E0xx (NXP / Impinj)      code known at 18 intervals, see custom_len()
     * The prefixes are unique, so a longer command never matches a shorter one's count.
     * For the access commands the 8-bit code, complete at 10 intervals, sets `rx_expect`. */
    uint8_t sent = 0, done = 0;
    if (rx_n == 55u && g_iv[2] > g_iv[1]){
        /* NXP EAS_Alarm: E004 1FFB DR M TRext CRC-16 after the TRcal preamble */
        static uint8_t eb[56]; size_t en = frame_bits(rx_n, eb);
        if (en == 52u && bv(eb, 0, 16) == 0xE004u && bv(eb, 16, 16) == 0x1FFBu && crc16_bits(eb, en) == 0x1D0Fu){
            sent = on_eas_alarm(eb, ts); done = 1;
        }
    } else if (rx_n == 25u && g_iv[2] > g_iv[1]){
        /* A frame with TRcal is a Query - or a longer custom command that also asks for a
         * reply at a new link rate (NXP EAS_Alarm): that one keeps collecting to 55 intervals. */
        gen2_cmd_t cmd; parse_frame(rx_n, &cmd);
        if (cmd.type == CMD_QUERY){
            uint8_t qb[25]; size_t qn = frame_bits(rx_n, qb);
            if (qn == 22u && crc5_ok(qb, 22)) sent = g_sniff ? sniff_cmd(SK_RN16, &cmd, 0) : on_query(&cmd, ts);
            else { g_nbadcrc5++; if (!g_sniff){ ev_begin(); log_s("QUERY ignored: CRC-5 error\r\n"); } }
            done = 1;
        }
    } else if ((rx_n == 6u || rx_n == 10u || rx_n == 11u || rx_n == 18u || rx_n == 20u || (rx_n == 28u && rx_bw_pending))
               && g_iv[2] <= g_iv[1]){
        gen2_cmd_t cmd; parse_frame(rx_n, &cmd);
        if      (rx_n == 6u  && cmd.type == CMD_QUERYREP){ g_nqrep++; sent = g_sniff ? sniff_cmd(SK_RN16, &cmd, 0) : on_queryrep(&cmd, ts); done = 1; }
        else if (rx_n == 11u && cmd.type == CMD_QUERYADJ){ sent = g_sniff ? sniff_cmd(SK_RN16, &cmd, 0) : on_queryadjust(&cmd, ts); done = 1; }
        else if (rx_n == 20u && cmd.type == CMD_ACK)     { sent = g_sniff ? sniff_cmd(SK_EPC, &cmd, 0) : on_ack(&cmd, ts); done = 1; }
        else if (rx_n == 10u && cmd.type == CMD_NAK){
            if (g_state != ST_READY) g_state = ST_ARBITRATE;
            g_awaiting = 0; done = 1;
            if (g_verbose >= 2u){ ev_lvl_begin(2); log_s("RX NAK\r\n"); }
        }
        else if (rx_n == 10u){
            uint8_t hb[8]; gen2_pie_classify(&g_iv[2], 8, rtcal_est(), hb);
            static const uint8_t alen[8] = { 42, 60, 68, 61, 62, 58, 0, 60 };   /* C1..C8 */
            rx_acode = bv(hb, 0, 8);
            rx_expect = (rx_acode >= 0xC1u && rx_acode <= 0xC8u) ? alen[rx_acode - 0xC1u] : 0u;
            rx_bw_pending = (rx_acode == 0xC7u);
            rx_e0_pending = (rx_acode == 0xE0u);
        }
        else if (rx_n == 18u && rx_e0_pending){            /* custom command: 16-bit code */
            uint8_t hb[16]; gen2_pie_classify(&g_iv[2], 16, rtcal_est(), hb);
            rx_e0_pending = 0;
            rx_acode = bv(hb, 0, 16);
            rx_expect = custom_len(rx_acode);
        }
        else if (rx_n == 28u && rx_bw_pending){           /* WordPtr and WordCount are in: 26 bits */
            uint8_t hb[16]; gen2_pie_classify(&g_iv[12], 16, rtcal_est(), hb);
            uint32_t wc = bv(hb, 8, 8);
            rx_bw_pending = 0;
            /* 8 + 2 + 8 + 8 + 16*count + 16 + 16 bits, plus the two frame-sync intervals */
            rx_expect = (!hb[0] && wc && 60u + 16u * wc < MAXSYM) ? 60u + 16u * wc : 0u;
        }
    } else if (rx_expect && rx_n == rx_expect && g_iv[2] <= g_iv[1]){
        static uint8_t ab[MAXSYM];
        size_t nb = frame_bits(rx_n, ab);
        if (crc16_bits(ab, nb) != 0x1D0Fu){
            g_nbadcrc++;
            if (!g_sniff){ ev_begin(); log_s("BADCRC code="); log_h4(rx_acode); log_s("\r\n"); }
        }
        else if (g_sniff) sniff_access(ab, nb, rx_acode);
        else if (g_killed) { }
        else if (improper(rx_acode)) { }
        else if (rx_acode >= 0xE000u){
            fault_take(FK_WRITE);
            sent = on_custom(ab, nb, ts);
            fault_log(FK_WRITE);
        }
        else {
            static const uint8_t kind_of[8] = { FK_REQRN, FK_READ, FK_WRITE, FK_KILL, FK_LOCK, FK_ACCESS, FK_WRITE, FK_WRITE };
            uint8_t kind = kind_of[rx_acode - 0xC1u];
            fault_take(kind);
            switch (rx_acode){
                case 0xC1u: sent = on_req_rn(ab, ts); break;
                case 0xC2u: sent = on_read(ab, ts);   break;
                case 0xC3u: sent = on_write(ab, ts);  break;
                case 0xC4u: sent = on_kill(ab, ts);   break;
                case 0xC5u: sent = on_lock(ab, ts);   break;
                case 0xC6u: sent = on_access(ab, ts); break;
                case 0xC7u: sent = on_block(ab, ts, 0); break;
                default:    sent = on_block(ab, ts, 1); break;
            }
            fault_log(kind);
        }
        if (!sent && !g_killed && !g_sniff){        /* wrong state, wrong handle or refused */
            ev_begin(); log_s("NOREPLY code="); log_h4(rx_acode); log_s(" state="); log_u(g_state);
            log_s(" handle="); log_h4(g_handle); log_s("\r\n");
        }
        rx_expect = 0; done = 1;
    }
    if (done) rx_n = 0;
    if (sent){ rx_seen = 0; rx_idle_t = TIM2->CNT; }
    if (rx_n >= MAXSYM) rx_n = 0;
}


/* ---------------- ISO 18000-6B (Type B) receiver - mode "M 6b" ----------------
 * One protocol at a time: in 6B mode the comparator's falling edges go here instead of rx_edge()
 * (the tools switch with "M 6b" / "M gen2"; RAM only for now). Reference: NXP UCODE HSL data
 * sheet (SL3ICS3001, "UCODE HSL ISO 18000-6B"), section 8-11.
 * Forward link: PREAMBLE_DETECT (>= 400 us steady carrier), PREAMBLE nine Manchester 0s (NRZ
 * half-bits "01" x 9, 1 = full carrier), START DELIMITER STDEL1 "1100111010" (reply at the
 * forward rate) or STDEL2 "11011100101" (reply at 4x), then Manchester bytes MSB first (0 = "01",
 * 1 = "10"): command, parameters, CRC-16 (CCITT, preset FFFF, inverted, MSB first).
 * Decoding from falling edges only (as TIM2 captures them): every bit has a transition in its
 * middle, so a fall at a bit's mid-point is a 1 and a bit whose mid-point passes without one is a
 * 0. Fall-to-fall intervals are 2, 3 or 4 half-bits in data; the header is found as four equal
 * 2-half-bit intervals (preamble) followed by the delimiter's signature (STDEL2 4,4,3 / STDEL1
 * 4,5,2 half-bits), which also gives the data phase. The rate is tracked and the time base
 * re-anchored on every fall. The frame length comes from the command code (data sheet Table 24);
 * the last bits are settled by time (b6_poll), not by an edge. Proven offline on a capture of
 * the LJYZN-105 and 2400 synthetic frames (scratch dec6b.py, 2026-11-23). */
volatile uint8_t g_proto = 0;                       /* 0 = Gen2, 1 = ISO 18000-6B */
enum { B6_HUNT, B6_DATA };
static uint8_t  b6_st = B6_HUNT, b6_ivn = 0, b6_del = 0;
static uint8_t  b6_have = 0;
static uint32_t b6_last = 0, b6_iv[8];
static uint32_t b6_h16 = 0;                         /* half-bit, TIM2 counts x 16 */
static int32_t  b6_rel = 0;                         /* half-bit index of the last fall, from data start */
static uint32_t b6_tref = 0;                        /* its time */
static uint8_t  b6_buf[20];
static uint32_t b6_nb = 0, b6_need = 0;             /* bits known, bits in this frame (0 = code not in yet) */
volatile uint32_t g_b6_frames = 0, g_b6_badcrc = 0, g_b6_err = 0, g_b6_unknown = 0;
static int b6_len(uint8_t c){                       /* bytes after the code, before the CRC (Table 24) */
    if (c <= 0x07u) return 10;
    switch (c){
    case 0x08: case 0x09: case 0x0A: case 0x15: case 0x16: return 0;
    case 0x0B: case 0x0C: case 0x0F: case 0x11: case 0x12: case 0x1D: case 0x52: return 9;
    case 0x0D: case 0x51: return 10;
    case 0x0E: case 0x13: case 0x17: case 0x18: case 0x19: case 0x1A: return 2;
    case 0x1B: return 14;
    case 0x1C: return 6;
    default: return -1;
    }
}
static const char *b6_name(uint8_t c){
    static const char *const gs[8] = { "GROUP_SELECT_EQ", "GROUP_SELECT_NE", "GROUP_SELECT_GT", "GROUP_SELECT_LT",
                                       "GROUP_UNSELECT_EQ", "GROUP_UNSELECT_NE", "GROUP_UNSELECT_GT", "GROUP_UNSELECT_LT" };
    if (c <= 0x07u) return gs[c];
    switch (c){
    case 0x08: return "FAIL"; case 0x09: return "SUCCESS"; case 0x0A: return "INITIALIZE";
    case 0x0B: return "DATA_READ"; case 0x0C: return "READ"; case 0x0D: return "WRITE";
    case 0x0E: return "WRITE_MULTIPLE"; case 0x0F: return "LOCK"; case 0x11: return "QUERY_LOCK";
    case 0x12: return "READ_VERIFY"; case 0x13: return "MULTIPLE_UNSELECT"; case 0x15: return "RESEND";
    case 0x16: return "CALIBRATE"; case 0x17: return "GROUP_SELECT_EQ_FLAGS"; case 0x18: return "GROUP_SELECT_NE_FLAGS";
    case 0x19: return "GROUP_UNSELECT_EQ_FLAGS"; case 0x1A: return "GROUP_UNSELECT_NE_FLAGS";
    case 0x1B: return "WRITE4BYTE"; case 0x1C: return "WRITE4BYTE_MULTIPLE"; case 0x1D: return "READ_VERIFY_4BYTE";
    case 0x51: return "READ_VARIABLE"; case 0x52: return "READ_PORT";
    default: return "?";
    }
}
static uint16_t b6_crc(const uint8_t *b, uint32_t n){
    uint16_t c = 0xFFFFu;
    for (uint32_t i = 0; i < n; i++){
        c ^= (uint16_t)(b[i] << 8);
        for (int k = 0; k < 8; k++) c = (c & 0x8000u) ? (uint16_t)((c << 1) ^ 0x1021u) : (uint16_t)(c << 1);
    }
    return (uint16_t)~c;
}
static void b6_hunt(void){ b6_st = B6_HUNT; b6_ivn = 0; }
/* ---------------- ISO 18000-6B tag: memory, states, commands, replies ----------------
 * Modelled on the NXP UCODE HSL (SL3ICS3001) data sheet: 224 bytes (UID in 0-7, MSB first), one
 * lock bit per byte, states READY / ID / DATA_EXCHANGE, the 8-bit COUNT and random bit for the
 * collision arbitration, FLAGS = DE_SB (bit 0) | WRITE_OK (bit 1), the "lockable" state that a
 * LOCK needs. RAM only for now (an MCU reset restores the factory image below).
 * Reply: QUIET (16 return bits - 0.75 forward bit, Table 20), RETURN PREAMBLE (NRZ "00 00 01 01 01 01 01 01 01 01 00 01 10
 * 11 00 01", 1 = antenna shorted), data + CRC-16 in FM0 (a transition at every bit boundary; a 0
 * has one in the middle too). Return rate = forward rate (STDEL1) or 4x (STDEL2), taken from the
 * half-bit just measured. The stream starts at the frame end with the quiet in it, and the data is
 * encoded behind the quiet + preamble while they play.
 * Responses (Table 26, with ERROR_OK / ERROR_NOK as Table 28's CRCs show: the data sheet's table
 * 26 has them swapped): ACKNOWLEDGE(_NOK) 00, ACKNOWLEDGE_OK 01, ERROR(_NOK) FF, ERROR_OK FE. */
#define B6_MEM 224u
enum { B6_READY, B6_ID, B6_DE };
static uint8_t  b6_mem[B6_MEM], b6_lockb[B6_MEM / 8u];
static uint8_t  b6_state = B6_READY, b6_count = 0, b6_desb = 0, b6_wok = 0, b6_wok_age = 0;
static int16_t  b6_lockable = -1;                   /* address marked lockable, -1 = IDLE */
static uint8_t  g_b6_dirty = 0;                     /* 6B image / mode differ from the 6B store */
volatile uint32_t g_b6_saves = 0;
static const char *b6_why = 0;                      /* why the last command naming us got no reply */
static uint32_t b6_rng = 0x6B6B1337u;
volatile uint32_t g_b6_tx = 0;
static void b6_factory(void){
    static const uint8_t uid[8] = { 0xE0, 0x04, 0x13, 0x37, 0xCA, 0xFE, 0xBA, 0xBE };
    for (uint32_t i = 0; i < B6_MEM; i++) b6_mem[i] = 0;
    for (uint32_t i = 0; i < 8u; i++) b6_mem[i] = uid[i];
    b6_mem[11] = 0x02;
    for (uint32_t i = 12; i <= 17u; i++) b6_mem[i] = 0xFF;
    b6_mem[220] = 0x57; b6_mem[221] = 0x5F; b6_mem[222] = 0x4F; b6_mem[223] = 0x4B;   /* "W_OK" */
    for (uint32_t i = 0; i < sizeof b6_lockb; i++) b6_lockb[i] = 0;
    b6_lockb[0] = 0xFF;                                                               /* UID locked */
    b6_state = B6_READY; b6_count = 0; b6_desb = 0; b6_wok = 0; b6_lockable = -1;
}
static uint8_t b6_locked(uint32_t a){ return (b6_lockb[a >> 3] >> (7u - (a & 7u))) & 1u; }
static uint8_t b6_flags(void){ return (uint8_t)((b6_wok ? 2u : 0u) | (b6_desb ? 1u : 0u)); }
static uint8_t b6_rand1(void){ b6_rng ^= b6_rng << 13; b6_rng ^= b6_rng >> 17; b6_rng ^= b6_rng << 5; return (uint8_t)(b6_rng & 1u); }
static void b6_power_reset(void){ b6_state = B6_READY; b6_count = 0; b6_lockable = -1; b6_wok = 0; }
/* 6B power loss: carrier off longer than this. Not the Gen2 time (g_por_us, a few ms): the LJYZN-105
 * switches its carrier off between the exchanges of one operation - ~20 ms between WRITE4BYTE and its
 * READ_VERIFY_4BYTE - and a reset there cleared WRITE_OK, so every verify was refused (2026-11-23).
 * A real card evidently keeps its state through that. Console "B p MS". */
static uint32_t b6_por_ms = 50u;
static uint8_t  b6_por_done = 1;

/* ---- reply */
static uint8_t  b6_txb[2u + B6_MEM + 2u];           /* bytes of the last reply (also for the self-test) */
static uint32_t b6_txn = 0;
static uint32_t b6_tx_end;                          /* TIM2 time the command ended */
static uint32_t b6_tx_lag = 0;                      /* console "B q N": extra quiet, TIM2 counts */
static uint8_t  b6_listen = 0;                      /* "M 6b listen": decode and log, never answer */
/* "B c": the next reply also records the detector (ADC, mean of 2 = 0.89 us) from the command's
 * last edge to the end of the reply, into the edge-trace buffer; "B c d" dumps it as ADCCAP. */
static uint8_t  b6_cap_arm = 0;
static int32_t  b6_late = 0;                        /* how late the last reply started, TIM2 counts */
/* bring-up knobs: "B o N" bit 0 = inverted modulation, bit 1 = reply at x1, bit 2 = at x4 (whatever
 * the delimiter asked); "B s N" = quiet before the return preamble in return half-bits, 0 = the data
 * sheet's (Table 20): 16 return bits - 0.75 forward bit = 26 half-bits at x4, 30 at x1. With a flat
 * 16 bits (32) the LJYZN-105 never saw the reply: it listens ~187 us after a command and must have
 * the preamble by then; the real card's first dip came 93.5 us after the frame (SDR, 2026-11-23). */
static uint8_t  b6_opt = 0, b6_quiet = 0;
static uint32_t b6_cap_n = 0, b6_cap_pre = 0;
static void scratch_taken(void){ b6_cap_n = 0; }
static void b6_reply(const uint8_t *d, uint32_t n){
    for (uint32_t i = 0; i < n; i++) b6_txb[i] = d[i];
    uint16_t c = b6_crc(d, n); b6_txb[n] = (uint8_t)(c >> 8); b6_txb[n + 1u] = (uint8_t)c; n += 2u;
    b6_txn = n;
    if (g_selftest) return;
    uint8_t *lv = g_bsrr_epc;                        /* the Gen2 EPC stream's buffer (rebuilt on M gen2) */
    uint8_t x4 = (b6_opt & 2u) ? 0u : (b6_opt & 4u) ? 1u : (b6_del == 2u);
    uint32_t hr16 = x4 ? b6_h16 / 4u : b6_h16;                          /* return half-bit x16 */
    const uint8_t SH = (b6_opt & 1u) ? LV_OPEN : LV_SHORT, OP = (b6_opt & 1u) ? LV_SHORT : LV_OPEN;
    uint32_t m = 0;
    uint32_t quiet = b6_quiet ? b6_quiet : (x4 ? 26u : 30u);
    for (uint32_t i = 0; i < quiet; i++) lv[m++] = LV_OPEN;             /* QUIET */
    static const char pre[] = "00000101010101010101000110110001";       /* RETURN PREAMBLE */
    for (int i = 0; i < 32; i++) lv[m++] = (pre[i] == '1') ? SH : OP;
    uint32_t total = m + 16u * n + 2u;
    g_epc_dirty = 1;
    uint32_t fire_at = b6_tx_end + b6_tx_lag;
    /* The last bit is settled only ~half a half-bit before the frame ends, so the reply is usually
     * due already (~11 us late on the LJYZN-105): drop that much of the quiet, so the return preamble
     * still starts 16 return bits after the frame end. */
    uint32_t skip = 0;
    int32_t ahead = (int32_t)(TIM2->CNT + 2u * CYC_US - fire_at);       /* + the time to arm */
    if (ahead > 0){ skip = ((uint32_t)ahead * 16u + hr16 - 1u) / hr16; if (skip + 1u > quiet) skip = quiet ? quiet - 1u : 0u; fire_at += skip * hr16 / 16u; }
    tx_arm(lv + skip, total - skip, (hr16 + 8u) / 16u - 1u);
    uint8_t *cap = (uint8_t *)g_trace; uint32_t cn = 0;
    if (b6_cap_arm){                                 /* samples before the reply starts */
        while ((int32_t)(TIM2->CNT - fire_at) < 0 && cn < 2u * TRACE_N){
            uint32_t s = adc_wait_sample(); s += adc_wait_sample(); cap[cn++] = (uint8_t)(s >> 5);
        }
        b6_cap_pre = cn;
    }
    while ((int32_t)(TIM2->CNT - fire_at) < 0) { }
    b6_late = (int32_t)(tx_go() - fire_at);
    uint8_t L = 1;                                                       /* preamble ends shorted */
    for (uint32_t i = 0; i < 8u * n; i++){                              /* encoded behind the head */
        uint8_t bit = (b6_txb[i >> 3] >> (7u - (i & 7u))) & 1u;
        L ^= 1u; lv[m++] = L ? SH : OP;
        if (!bit) L ^= 1u;
        lv[m++] = L ? SH : OP;
    }
    L ^= 1u; lv[m++] = L ? SH : OP;                                     /* closing transition */
    lv[m++] = LV_OPEN;
    if (b6_cap_arm){
        while (DMA1_Channel1->CNDTR && cn < 2u * TRACE_N){
            uint32_t s = adc_wait_sample(); s += adc_wait_sample(); cap[cn++] = (uint8_t)(s >> 5);
        }
        for (uint32_t k = 0; k < 64u && cn < 2u * TRACE_N; k++){ uint32_t s = adc_wait_sample(); s += adc_wait_sample(); cap[cn++] = (uint8_t)(s >> 5); }
        b6_cap_n = cn; b6_cap_arm = 0;
    }
    tx_wait();
    TIM2->SR = 0; (void)TIM2->CCR1;                                      /* our own backscatter edges */
    g_b6_tx++;
}
static void b6_uid_reply(void){ b6_reply(b6_mem, 8); }

/* GROUP_(UN)SELECT memory comparison: the bytes the mask selects, MSB = the byte at ADDRESS.
 * op 0 EQ, 1 NE, 2 GT, 3 LT. */
static uint8_t b6_cmp(uint8_t op, uint8_t addr, uint8_t mask, const uint8_t *d){
    int r = 0;                                                           /* memory vs data, MSB first */
    for (uint32_t i = 0; i < 8u && !r; i++){
        if (!(mask & (0x80u >> i))) continue;
        uint8_t mv = (addr + i < B6_MEM) ? b6_mem[addr + i] : 0u;
        r = (mv > d[i]) - (mv < d[i]);
    }
    return op == 0 ? r == 0 : op == 1 ? r != 0 : op == 2 ? r > 0 : r < 0;
}
static uint8_t b6_uid_is(const uint8_t *id){ for (int i = 0; i < 8; i++) if (id[i] != b6_mem[i]) return 0; return 1; }
static void b6_written(uint8_t ok){ b6_wok = ok; b6_wok_age = 0; g_b6_dirty = 1; }
/* One CRC-checked command (b[0] = code). */
static void b6_cmd(const uint8_t *b, uint32_t n){
    uint8_t c = b[0], prev_lockable_ok = 0;
    (void)n; b6_why = 0;
    if (b6_wok && ++b6_wok_age >= 2u) b6_wok = 0;    /* WRITE_OK goes at the 2nd command after a write */
    int16_t lockable = b6_lockable; b6_lockable = -1;    /* any command ends LOCKABLE unless it sets it again */
    (void)prev_lockable_ok;
    const uint8_t *id = &b[1];
    uint8_t addr_after_id = b[9];
    switch (c){
    case 0x00: case 0x01: case 0x02: case 0x03:      /* GROUP_SELECT_xx  ADDRESS BYTE_MASK WORD_DATA */
        if (b[1] >= B6_MEM) return;
        if (b6_state == B6_READY && b6_cmp(c, b[1], b[2], &b[3])){ b6_state = B6_ID; b6_count = 0; b6_uid_reply(); }
        else if (b6_state == B6_ID){ b6_count = 0; b6_uid_reply(); }
        return;
    case 0x04: case 0x05: case 0x06: case 0x07:      /* GROUP_UNSELECT_xx */
        if (b[1] >= B6_MEM || b6_state != B6_ID) return;
        if (b6_cmp((uint8_t)(c - 4u), b[1], b[2], &b[3])) b6_state = B6_READY;
        else { b6_count = 0; b6_uid_reply(); }
        return;
    case 0x17: case 0x18: {                          /* GROUP_SELECT_EQ/NE_FLAGS  BYTE_MASK BYTE_DATA */
        uint8_t eq = (b6_flags() & b[1]) == (b[2] & b[1]);
        if (b6_state == B6_READY && (c == 0x17 ? eq : !eq)){ b6_state = B6_ID; b6_count = 0; b6_uid_reply(); }
        else if (b6_state == B6_ID){ b6_count = 0; b6_uid_reply(); }
        return;
    }
    case 0x19: case 0x1A: {                          /* GROUP_UNSELECT_EQ/NE_FLAGS */
        if (b6_state != B6_ID) return;
        uint8_t eq = (b6_flags() & b[1]) == (b[2] & b[1]);
        if (c == 0x19 ? eq : !eq) b6_state = B6_READY;
        else { b6_count = 0; b6_uid_reply(); }
        return;
    }
    case 0x13:                                       /* MULTIPLE_UNSELECT  ADDRESS BYTE_DATA */
        if (b[1] >= B6_MEM || b6_state != B6_ID) return;
        if (b6_mem[b[1]] == b[2] && b6_wok) b6_state = B6_READY;
        else { b6_count = 0; b6_uid_reply(); }
        return;
    case 0x08:                                       /* FAIL */
        if (b6_state != B6_ID) return;
        if ((b6_count || b6_rand1()) && b6_count != 0xFFu) b6_count++;
        if (!b6_count) b6_uid_reply();
        return;
    case 0x09:                                       /* SUCCESS */
        if (b6_state != B6_ID) return;
        if (b6_count) b6_count--;
        if (!b6_count) b6_uid_reply();
        return;
    case 0x15:                                       /* RESEND */
        if (b6_state == B6_ID && !b6_count) b6_uid_reply();
        return;
    case 0x0A:                                       /* INITIALIZE */
        b6_state = B6_READY; b6_desb = 0;
        return;
    case 0x16:                                       /* CALIBRATE: not in this chip's behaviour list */
        return;
    case 0x0E: case 0x1C: {                          /* WRITE_MULTIPLE / WRITE4BYTE_MULTIPLE: no reply */
        if (b[1] >= B6_MEM || (b6_state != B6_ID && b6_state != B6_DE)) return;
        if (c == 0x0E){ if (!b6_locked(b[1])){ b6_mem[b[1]] = b[2]; b6_written(1); } return; }
        if (b[1] & 3u) return;
        uint8_t ok = 1;
        for (uint32_t i = 0; i < 4u; i++) if ((b[2] & (0x80u >> i)) && b6_locked(b[1] + i)) ok = 0;
        if (ok){ for (uint32_t i = 0; i < 4u; i++) if (b[2] & (0x80u >> i)) b6_mem[b[1] + i] = b[3 + i]; b6_written(1); }
        return;
    }
    default: break;
    }
    /* the rest name the tag: ID(8) ADDRESS ... */
    if (b6_len(c) < 9) return;
    if (!b6_uid_is(id)) return;                      /* not us: no reply, state unchanged (Table 5) */
    if (addr_after_id >= B6_MEM){ b6_why = "address beyond DF"; return; }
    uint8_t a = addr_after_id;
    switch (c){
    case 0x0B:                                       /* DATA_READ (ID, DATA_EXCHANGE) */
        if (b6_state == B6_READY){ b6_why = "DATA_READ in READY"; return; }
        /* fall through */
    case 0x0C: {                                     /* READ: 8 bytes */
        uint8_t r[8];
        for (uint32_t i = 0; i < 8u; i++) r[i] = (a + i < B6_MEM) ? b6_mem[a + i] : 0u;
        b6_state = B6_DE; b6_desb = 1; b6_lockable = a;
        b6_reply(r, 8);
        return;
    }
    case 0x51: {                                     /* READ_VARIABLE: (LENGTH+1) x 8 bytes */
        uint32_t blocks = (uint32_t)b[10] + 1u, len = blocks * 8u;
        if (len > B6_MEM) len = B6_MEM;
        uint8_t *r = g_rbits;                             /* up to 224 bytes */
        for (uint32_t i = 0; i < len; i++) r[i] = (a + i < B6_MEM) ? b6_mem[a + i] : 0u;
        b6_state = B6_DE; b6_desb = 1;
        b6_reply(r, len);
        return;
    }
    case 0x12:                                       /* READ_VERIFY: 1 byte, needs WRITE_OK */
        if (!b6_wok){ b6_why = "READ_VERIFY with WRITE_OK clear"; return; }
        b6_state = B6_DE; b6_desb = 1; b6_lockable = a;
        b6_reply(&b6_mem[a], 1);
        return;
    case 0x1D: {                                     /* READ_VERIFY_4BYTE */
        if (!b6_wok){ b6_why = "READ_VERIFY_4BYTE with WRITE_OK clear"; return; }
        uint8_t r[4];
        for (uint32_t i = 0; i < 4u; i++) r[i] = (a + i < B6_MEM) ? b6_mem[a + i] : 0u;
        b6_state = B6_DE; b6_desb = 1;
        b6_reply(r, 4);
        return;
    }
    case 0x52: {                                     /* READ_PORT: port 0 = flags */
        uint8_t r = (a == 0u) ? b6_flags() : 0u;
        b6_state = B6_DE; b6_desb = 1;
        b6_reply(&r, 1);
        return;
    }
    case 0x0D: {                                     /* WRITE: ADDRESS BYTE_DATA */
        b6_state = B6_DE; b6_desb = 1; b6_lockable = a;
        uint8_t r = b6_locked(a) ? 0xFFu : 0x00u;
        b6_reply(&r, 1);
        if (!r){ b6_mem[a] = b[10]; b6_written(1); } else b6_written(0);
        return;
    }
    case 0x1B: {                                     /* WRITE4BYTE: ADDRESS BYTE_MASK 4BYTE_DATA */
        if (a & 3u){ b6_why = "WRITE4BYTE not on a 4-byte boundary"; return; }
        b6_state = B6_DE; b6_desb = 1;
        uint8_t lk = 0;
        for (uint32_t i = 0; i < 4u; i++) if ((b[10] & (0x80u >> i)) && b6_locked(a + i)) lk = 1;
        uint8_t r = lk ? 0xFFu : 0x00u;
        b6_reply(&r, 1);
        if (!lk){ for (uint32_t i = 0; i < 4u; i++) if (b[10] & (0x80u >> i)) b6_mem[a + i] = b[11 + i]; b6_written(1); }
        else b6_written(0);
        return;
    }
    case 0x0F: {                                     /* LOCK (DATA_EXCHANGE, byte marked lockable) */
        if (b6_state != B6_DE){ b6_why = "LOCK outside DATA_EXCHANGE"; return; }
        uint8_t ok = (lockable == (int16_t)a);
        uint8_t r = 0x00u;                           /* ACKNOWLEDGE, or ACKNOWLEDGE_NOK (also 00) */
        b6_reply(&r, 1);
        if (ok){ b6_lockb[a >> 3] |= (uint8_t)(0x80u >> (a & 7u)); b6_written(1); }
        return;
    }
    case 0x11: {                                     /* QUERY_LOCK */
        b6_state = B6_DE; b6_desb = 1; b6_lockable = a;
        uint8_t r = b6_locked(a) ? (b6_wok ? 0xFEu : 0xFFu) : (b6_wok ? 0x01u : 0x00u);
        b6_reply(&r, 1);
        return;
    }
    default: return;
    }
}

/* B d | B w ADDR HH.. | B l ADDR 0|1 | B r | B q US | B t   (addresses / data hex; changes go to the 6B
 * store in flash once the reader's carrier is gone, or at once with "save"):
 * dump, write bytes (ignoring locks), set / clear a lock bit, factory image, extra reply quiet,
 * self-test. */
COLD static uint8_t b6_console(const char *arg){
    char c = *arg; const char *q = skip_sp(arg + (c ? 1 : 0)); uint32_t a, v;
    if (c == 't'){ b6_selftest(); return 1; }
    if (c == 'c' && *q == 'd'){
        out_s("ADCCAP n="); out_u(b6_cap_n); out_s(" dec=2 ns="); out_u(2u * ADC_SAMPLE_NS); out_s(" idle="); out_u(g_idle);
        out_s(" carrier=0 pre="); out_u(b6_cap_pre);
        uint8_t *cap = (uint8_t *)g_trace;
        for (uint32_t i = 0; i < b6_cap_n; i++){
            if (!(i & 63u)) out_s("\r\n");
            out_c("0123456789ABCDEF"[cap[i] >> 4]); out_c("0123456789ABCDEF"[cap[i] & 15u]);
        }
        out_s("\r\nADCCAP_END\r\n");
        return 1;
    }
    if (c == 'c'){ b6_cap_arm = 1; b6_cap_n = 0; log_begin(); log_s("OK B c (next 6B reply recorded)\r\n"); return 1; }
    if (c == 'd'){
        log_begin();
        for (uint32_t i = 0; i < B6_MEM; i++){
            if (!(i % 32u)){ if (i) log_s("\r\n"); log_s("B6MEM "); log_h4(i); }
            log_c(' '); log_c("0123456789ABCDEF"[b6_mem[i] >> 4]); log_c("0123456789ABCDEF"[b6_mem[i] & 15u]);
        }
        log_s("\r\nB6LOCK");
        for (uint32_t i = 0; i < sizeof b6_lockb; i++){ log_c(' '); log_c("0123456789ABCDEF"[b6_lockb[i] >> 4]); log_c("0123456789ABCDEF"[b6_lockb[i] & 15u]); }
        log_kv("\r\nB6STATE state=", b6_state); log_kv(" count=", b6_count); log_kv(" desb=", b6_desb);
        log_kv(" write_ok=", b6_wok); log_s(" lockable=");
        if (b6_lockable < 0) log_s("none"); else log_u((uint32_t)b6_lockable);
        log_kv(" frames=", g_b6_frames); log_kv(" badcrc=", g_b6_badcrc); log_kv(" coding=", g_b6_err);
        log_kv(" unknown=", g_b6_unknown); log_kv(" tx=", g_b6_tx); log_kv(" lag_us=", b6_tx_lag / CYC_US); log_kv(" listen=", b6_listen); log_kv(" por_ms=", b6_por_ms); log_kv(" unsaved=", g_b6_dirty); log_kv(" saves=", g_b6_saves);
        log_s("\r\nB6 END\r\n");
        return 1;
    }
    uint8_t ok = 1;
    if (c == 'r') b6_factory();
    else if (c == 'q'){ if (decnum(q, &v) && v <= 2000u) b6_tx_lag = v * CYC_US; else ok = 0; }
    else if (c == 'o'){ if (decnum(q, &v) && v <= 7u) b6_opt = (uint8_t)v; else ok = 0; }
    else if (c == 's'){ if (decnum(q, &v) && v <= 64u) b6_quiet = (uint8_t)v; else ok = 0; }
    else if (c == 'p'){ if (decnum(q, &v) && v >= 1u && v <= 2000u) b6_por_ms = v; else ok = 0; }
    else if (c == 'w'){
        const char *p = hexnum(q, &a);
        if (!p || a >= B6_MEM) ok = 0;
        else {
            p = skip_sp(p); uint8_t by;
            while (a < B6_MEM && hexbyte(p, &by)){ b6_mem[a++] = by; p = skip_sp(p + 2); }
            if (*p) ok = 0;
        }
    }
    else if (c == 'l'){
        const char *p = hexnum(q, &a);
        if (!p || a >= B6_MEM || !decnum(p, &v) || v > 1u) ok = 0;
        else if (v) b6_lockb[a >> 3] |= (uint8_t)(0x80u >> (a & 7u));
        else b6_lockb[a >> 3] &= (uint8_t)~(0x80u >> (a & 7u));
    }
    else return 0;
    if (ok) g_b6_dirty = 1;
    log_begin(); log_s(ok ? "OK B " : "ERR B "); log_s(arg); log_s("\r\n");
    return 1;
}


/* ---------------- 6B store: memory, locks and the protocol mode in MCU flash pages 60-61 --------
 * Records of 512 bytes (4 per page), appended; the valid one with the highest sequence wins, the
 * other page is erased once the current one is half full - the Gen2 image's scheme (pages 62-63).
 * Layout: magic "B6N1", seq, mode (0 Gen2 / 1 6B), 3 spare, memory (224), locks (28), CRC-16 of the
 * 264 bytes before it; 34 64-bit words are programmed, the rest of the slot stays erased. Built byte
 * by byte from the live state (no RAM buffer). Saved like the Gen2 image: carrier gone, stopped if a
 * reader starts. A factory reset ("r") leaves both the 6B image and the mode alone ("B r" resets the
 * 6B image). No record: factory 6B image, Gen2 mode. */
#define B6NV_MAGIC 0x314E3642u                       /* "B6N1" */
#define B6NV_SLOT  512u
#define B6NV_SLOTS 4u
#define B6NV_DATA  264u
#define B6NV_WORDS 34u
#define B6NV_BASE(pg) (0x08000000u + FW_PAGE * (FW_B6NV_PAGE0 + (pg)))
static uint32_t b6nv_pg = 0, b6nv_slot = 0, b6nv_seq = 0;
static uint8_t b6nv_byte(uint32_t i, uint32_t seq, uint16_t crc){
    if (i < 4u) return (uint8_t)(B6NV_MAGIC >> (8u * i));
    if (i < 8u) return (uint8_t)(seq >> (8u * (i - 4u)));
    if (i == 8u) return g_proto;
    if (i < 12u) return 0u;
    if (i < 12u + B6_MEM) return b6_mem[i - 12u];
    if (i < B6NV_DATA) return b6_lockb[i - 12u - B6_MEM];
    if (i == B6NV_DATA) return (uint8_t)(crc >> 8);
    if (i == B6NV_DATA + 1u) return (uint8_t)crc;
    return 0xFFu;
}
static uint16_t b6nv_crc_live(uint32_t seq){
    uint16_t c = 0xFFFFu;
    for (uint32_t i = 0; i < B6NV_DATA; i++){
        c ^= (uint16_t)(b6nv_byte(i, seq, 0) << 8);
        for (int k = 0; k < 8; k++) c = (c & 0x8000u) ? (uint16_t)((c << 1) ^ 0x1021u) : (uint16_t)(c << 1);
    }
    return (uint16_t)~c;
}
static uint8_t b6nv_valid(const uint8_t *r){
    if (*(const uint32_t *)r != B6NV_MAGIC) return 0;
    uint16_t c = b6_crc(r, B6NV_DATA);
    return c == (uint16_t)((r[B6NV_DATA] << 8) | r[B6NV_DATA + 1u]);
}
static uint32_t b6nv_first_free(uint32_t pg){
    for (uint32_t i = 0; i < B6NV_SLOTS; i++) if (nv_blank((const uint32_t *)(B6NV_BASE(pg) + i * B6NV_SLOT), 2u)) return i;
    return B6NV_SLOTS;
}
static void b6nv_load(void){
    const uint8_t *best = 0; uint32_t bpg = 0;
    for (uint32_t pg = 0; pg < 2u; pg++)
        for (uint32_t i = 0; i < B6NV_SLOTS; i++){
            const uint8_t *r = (const uint8_t *)(B6NV_BASE(pg) + i * B6NV_SLOT);
            if (b6nv_valid(r) && (!best || *(const uint32_t *)(r + 4) > b6nv_seq)){ best = r; bpg = pg; b6nv_seq = *(const uint32_t *)(r + 4); }
        }
    if (!best){ b6nv_pg = 0; b6nv_slot = b6nv_first_free(0); b6nv_seq = 0; return; }
    for (uint32_t i = 0; i < B6_MEM; i++) b6_mem[i] = best[12u + i];
    for (uint32_t i = 0; i < sizeof b6_lockb; i++) b6_lockb[i] = best[12u + B6_MEM + i];
    g_proto = best[8] ? 1u : 0u;
    b6nv_pg = bpg; b6nv_slot = b6nv_first_free(bpg);
}
static void b6nv_save(void){
    uint32_t seq = b6nv_seq + 1u;
    uint16_t crc = b6nv_crc_live(seq);
    if (b6nv_seq){                                       /* unchanged since the last record? */
        for (uint32_t pg = 0; pg < 2u; pg++)
            for (uint32_t i = 0; i < B6NV_SLOTS; i++){
                const uint8_t *r = (const uint8_t *)(B6NV_BASE(pg) + i * B6NV_SLOT);
                if (!b6nv_valid(r) || *(const uint32_t *)(r + 4) != b6nv_seq) continue;
                uint8_t same = 1;
                for (uint32_t k = 8; k < B6NV_DATA && same; k++) if (r[k] != b6nv_byte(k, seq, crc)) same = 0;
                if (same){ g_b6_dirty = 0; return; }
            }
    }
    if (b6nv_slot >= B6NV_SLOTS){
        uint32_t other = b6nv_pg ^ 1u;
        if (!nv_blank((const uint32_t *)B6NV_BASE(other), 512u)) return;    /* wait for b6nv_erase_spare() */
        b6nv_pg = other; b6nv_slot = 0;
    }
    uint32_t addr = B6NV_BASE(b6nv_pg) + b6nv_slot * B6NV_SLOT;
    b6nv_slot++;
    nv_unlock();
    FLASH->CR = FLASH_CR_PG;
    uint8_t aborted = 0;
    for (uint32_t w = 0; w < B6NV_WORDS; w++){
        if ((TIM2->SR & TIM_SR_CC1IF_Msk) || (COMP1->CSR & COMP_CSR_VALUE)){ aborted = 1; break; }
        uint32_t lo = 0, hi = 0;
        for (uint32_t k = 0; k < 4u; k++){ lo |= (uint32_t)b6nv_byte(8u * w + k, seq, crc) << (8u * k); hi |= (uint32_t)b6nv_byte(8u * w + 4u + k, seq, crc) << (8u * k); }
        *(volatile uint32_t *)(addr + 8u * w) = lo;
        *(volatile uint32_t *)(addr + 8u * w + 4u) = hi;
        flash_wait();
    }
    nv_lock();
    slow_done("6B store save");
    if (aborted){ ev_begin(); log_s("6B store save interrupted by a reader - will retry\r\n"); return; }
    if (!b6nv_valid((const uint8_t *)addr)){ g_nverr++; ev_begin(); log_s("6B store save FAILED\r\n"); return; }
    b6nv_seq = seq; g_b6_dirty = 0; g_b6_saves++;
    ev_begin(); log_s("6B store saved (page "); log_u(FW_B6NV_PAGE0 + b6nv_pg); log_s(" slot "); log_u(b6nv_slot - 1u); log_s(")\r\n");
}
static void b6nv_erase_spare(void){
    uint32_t other = b6nv_pg ^ 1u;
    if (b6nv_slot < B6NV_SLOTS / 2u || nv_blank((const uint32_t *)B6NV_BASE(other), 512u)) return;
    if ((TIM2->SR & TIM_SR_CC1IF_Msk) || (COMP1->CSR & COMP_CSR_VALUE)) return;
    nv_unlock();
    FLASH->CR = FLASH_CR_PER | ((FW_B6NV_PAGE0 + other) << FLASH_CR_PNB_Pos);
    FLASH->CR |= FLASH_CR_STRT;
    flash_wait();
    nv_lock();
    slow_done("6B store erase");
}

/* ---------------- protocol switch, mode LED and user button ----------------
 * PA0 = the core board's K1 / rev3 SW3 USER (to ground, internal pull-up): a press toggles Gen2 / 6B
 * (saved in the 6B store). PC13 = the core board's LED / rev3 D7 (lit when low; open-drain, never
 * driven high - PC13 may not source): off in Gen2, on in 6B, inverted for 50 ms after each reply. */
static uint8_t  btn_stable = 1, btn_raw = 1; static uint32_t btn_t = 0;
static void proto_set(uint8_t p, const char *why){
    if (p == g_proto) return;
    g_proto = p;
    if (p){ b6_hunt(); b6_have = 0; }
    else { rx_wake(0); g_epc_dirty = 1; g_prep_ok = 0; }
    g_b6_dirty = 1;
    ev_begin(); log_s("MODE "); log_s(p ? "6b" : "gen2"); log_s(" ("); log_s(why); log_s(")\r\n");
}
static void ui_init(void){
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOCEN; (void)RCC->AHB2ENR;
    GPIOC->BSRR = 1u << 13;                                          /* released = off */
    GPIOC->OTYPER |= 1u << 13;                                       /* open-drain */
    GPIOC->MODER = (GPIOC->MODER & ~(3u << 26)) | (1u << 26);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~3u) | 1u;                        /* PA0 pull-up (input: reset state) */
    GPIOA->MODER &= ~3u;
}
static void ui_poll(void){
    uint8_t on = g_proto ^ (uint8_t)((int32_t)(g_ms - g_led_until_tx) < 0);
    if (on) GPIOC->BRR = 1u << 13; else GPIOC->BSRR = 1u << 13;
    uint8_t r = (uint8_t)(GPIOA->IDR & 1u);
    if (r != btn_raw){ btn_raw = r; btn_t = g_ms; }
    else if (r != btn_stable && g_ms - btn_t >= 30u){
        btn_stable = r;
        if (!r) proto_set(g_proto ^ 1u, "button");
    }
}

/* the last decoded frame, for the self-test */
static uint8_t  b6_got[20], b6_got_n = 0, b6_got_del = 0, b6_got_ok = 0;
static void b6_frame(void){
    uint32_t n = b6_need / 8u;
    uint8_t ok = b6_crc(b6_buf, n - 2u) == (uint16_t)((b6_buf[n - 2u] << 8) | b6_buf[n - 1u]);
    for (uint32_t i = 0; i < n; i++) b6_got[i] = b6_buf[i];
    b6_got_n = (uint8_t)n; b6_got_del = b6_del; b6_got_ok = ok;
    if (ok) g_b6_frames++; else g_b6_badcrc++;
    b6_txn = 0;
    if (ok && !b6_listen){                         /* answer first, log after */
        b6_tx_end = b6_tref + (uint32_t)(((int32_t)(2u * b6_need) - b6_rel) * (int32_t)b6_h16 / 16);
        b6_cmd(b6_buf, n);
    }
    if (!g_selftest && (!ok || g_verbose >= 1u)){
        if (ok) ev_lvl_begin(1); else ev_begin();
        log_s("6B RX "); log_s(b6_name(b6_buf[0])); log_s(" STDEL"); log_u(b6_del);
        log_s(ok ? " crc ok:" : " BAD CRC:");
        for (uint32_t i = 0; i < n; i++){ log_c(' '); log_c("0123456789ABCDEF"[b6_buf[i] >> 4]); log_c("0123456789ABCDEF"[b6_buf[i] & 15u]); }
        log_s(" (half-bit "); log_u((b6_h16 * 10u / 16u) / CYC_US); log_s("00 ns)\r\n");
        if (b6_txn){
            ev_lvl_begin(1); log_s("6B TX");
            for (uint32_t i = 0; i < b6_txn; i++){ log_c(' '); log_c("0123456789ABCDEF"[b6_txb[i] >> 4]); log_c("0123456789ABCDEF"[b6_txb[i] & 15u]); }
            log_s(" state="); log_u(b6_state); log_s(" count="); log_u(b6_count);
            log_s(" late_ns="); log_u((uint32_t)(b6_late > 0 ? b6_late : 0) * 1000u / CYC_US); log_s("\r\n");
        }
    }
    if (ok && !b6_txn && b6_why && !g_selftest && g_verbose >= 1u){
        ev_lvl_begin(1); log_s("6B NOREPLY "); log_s(b6_why); log_s(" state="); log_u(b6_state);
        log_s(" write_ok="); log_u(b6_wok); log_s(" por="); log_u(g_npor); log_s("\r\n");
    }
    if (b6_txn) b6_have = 0;                       /* our reply's edges are not the next frame's */
    b6_hunt();
}
/* Bits whose mid-point (plus half a half-bit) is before `now` and had no fall are 0. Returns 1
 * when this completed a frame (or dropped it). */
static uint8_t b6_check(uint32_t now){
    if (b6_st != B6_DATA) return 0;
    uint32_t el = now - b6_tref;
    if (el > 1000000u) el = 1000000u;                                   /* ~6 ms: no overflow below */
    int32_t hp16 = b6_rel * 16 + (int32_t)((el * 256u) / b6_h16);       /* half-bit position x16 */
    if (hp16 > 24){
        uint32_t known = (uint32_t)((hp16 - 24) / 32) + 1u;
        if (known > 8u * sizeof b6_buf) known = 8u * sizeof b6_buf;
        if (known > b6_nb) b6_nb = known;
    }
    if (!b6_need && b6_nb >= 8u){
        int l = b6_len(b6_buf[0]);
        if (l < 0){
            g_b6_unknown++;
            if (!g_selftest){ ev_begin(); log_s("6B RX unknown command code "); log_h4(b6_buf[0]); log_s("\r\n"); }
            b6_hunt(); return 1;
        }
        b6_need = 8u * (1u + (uint32_t)l + 2u);
    }
    if (b6_need && b6_nb >= b6_need){ b6_frame(); return 1; }
    return 0;
}
static void b6_edge(uint32_t t){
    if (!b6_have){ b6_have = 1; b6_last = t; return; }
    uint32_t d = t - b6_last; b6_last = t;
    if (b6_st == B6_DATA){
        if (b6_check(t - (3u * b6_h16) / 160u)){ b6_ivn = 0; return; }   /* the frame ended before this fall */
        uint32_t n = (d * 16u + b6_h16 / 2u) / b6_h16;
        if (n < 2u || n > 4u){ g_b6_err++; b6_hunt(); return; }
        b6_rel += (int32_t)n;
        b6_h16 += (int32_t)((d * 16u) / n - b6_h16) / 8;                 /* track the rate */
        b6_tref = t;
        if (b6_rel & 1){                                                 /* a fall mid-bit: a 1 */
            uint32_t k = (uint32_t)(b6_rel - 1) / 2u;
            if (k < b6_nb || k >= 8u * sizeof b6_buf){ g_b6_err++; b6_hunt(); return; }
            b6_buf[k >> 3] |= (uint8_t)(0x80u >> (k & 7u));
            b6_nb = k + 1u;
        }
        b6_check(t);
        return;
    }
    if (b6_ivn == 8u){ for (int i = 0; i < 7; i++) b6_iv[i] = b6_iv[i + 1]; b6_ivn = 7u; }
    b6_iv[b6_ivn++] = d;
    if (b6_ivn < 7u) return;
    const uint32_t *p = &b6_iv[b6_ivn - 7u];                             /* 4 preamble + 3 delimiter */
    uint32_t h2 = (p[0] + p[1] + p[2] + p[3]) / 4u;                      /* 2 half-bits */
    if (!h2) return;
    for (int i = 0; i < 4; i++){ uint32_t e = p[i] > h2 ? p[i] - h2 : h2 - p[i]; if (e * 5u > h2) return; }
    uint32_t s[3];
    for (int i = 0; i < 3; i++) s[i] = (p[4 + i] * 4u + h2 / 2u) / (2u * h2);   /* in half-bits, rounded */
    uint8_t del = (s[0] == 4u && s[1] == 4u && s[2] == 3u) ? 2u : (s[0] == 4u && s[1] == 5u && s[2] == 2u) ? 1u : 0u;
    if (!del) return;
    b6_del = del; b6_h16 = h2 * 8u; b6_rel = (del == 2u) ? -2 : -1; b6_tref = t;
    for (unsigned i = 0; i < sizeof b6_buf; i++) b6_buf[i] = 0;
    b6_nb = 0; b6_need = 0; b6_st = B6_DATA;
}
static void b6_poll(uint32_t now){ b6_check(now); }

/* "B t" part 2: the command handler, one command at a time (no radio, no flash; the 6B image and
 * state are saved in the edge-trace buffer and put back afterwards). */
static uint32_t b6t_pass, b6t_fail;
COLD static void b6t(const char *what, const uint8_t *f, uint32_t n, const uint8_t *exp, int en){
    b6_txn = 0;
    g_selftest = 1; b6_cmd(f, n); g_selftest = 0;       /* no radio; the report below may print */
    uint8_t ok = (en < 0) ? (b6_txn == 0) : (b6_txn == (uint32_t)en + 2u);
    for (int i = 0; ok && i < en; i++) ok = b6_txb[i] == exp[i];
    if (ok){ b6t_pass++; return; }
    b6t_fail++;
    log_begin(); log_s("6B SELFTEST FAIL: "); log_s(what); log_s(" (reply "); log_u(b6_txn); log_s(" bytes)\r\n");
}
COLD static void b6t_chk(const char *what, uint8_t ok){
    if (ok){ b6t_pass++; return; }
    b6t_fail++; log_begin(); log_s("6B SELFTEST FAIL: "); log_s(what); log_s("\r\n");
}
COLD static void b6_cmdtest(void){
    uint8_t *save = SCRATCH + 1024;
    for (uint32_t i = 0; i < B6_MEM; i++) save[i] = b6_mem[i];
    for (uint32_t i = 0; i < sizeof b6_lockb; i++) save[B6_MEM + i] = b6_lockb[i];
    uint8_t s_state = b6_state, s_count = b6_count, s_desb = b6_desb, s_wok = b6_wok, s_dirty = g_b6_dirty;
    int16_t s_lockable = b6_lockable;
    b6t_pass = b6t_fail = 0;
    b6_factory();
    static const uint8_t U[8] = { 0xE0, 0x04, 0x13, 0x37, 0xCA, 0xFE, 0xBA, 0xBE };
    uint8_t f[20], e[16];
#define B6F(...) do { static const uint8_t t_[] = { __VA_ARGS__ }; for (unsigned i_ = 0; i_ < sizeof t_; i_++) f[i_] = t_[i_]; } while (0)
#define B6ID(at) do { for (int i_ = 0; i_ < 8; i_++) f[(at) + i_] = U[i_]; } while (0)
    B6F(0x00, 0x00, 0x00, 0, 0, 0, 0, 0, 0, 0, 0);                     /* GS_EQ mask 0: everyone */
    b6t("GROUP_SELECT_EQ mask 0 -> UID", f, 11, U, 8); b6t_chk("selected tag is in ID", b6_state == B6_ID);
    b6t("GROUP_SELECT_EQ again in ID -> UID", f, 11, U, 8);
    B6F(0x04, 0x00, 0xFF); B6ID(3);                                     /* GU_EQ on the UID: unselect */
    b6t("GROUP_UNSELECT_EQ matching -> silent", f, 11, 0, -1); b6t_chk("unselected tag is READY", b6_state == B6_READY);
    B6F(0x01, 0x00, 0xFF); B6ID(3);                                     /* GS_NE on own UID: no */
    b6t("GROUP_SELECT_NE on own UID -> silent", f, 11, 0, -1);
    B6F(0x00, 0x00, 0xC0, 0xE0, 0x04, 0, 0, 0, 0, 0, 0);                /* GS_EQ on 2 bytes E0 04 */
    b6t("GROUP_SELECT_EQ E004 -> UID", f, 11, U, 8);
    B6F(0x02, 0x00, 0xC0, 0xE0, 0x03, 0, 0, 0, 0, 0, 0);
    b6_state = B6_READY; b6t("GROUP_SELECT_GT E003 -> UID", f, 11, U, 8);
    B6F(0x03, 0x00, 0xC0, 0xE0, 0x03, 0, 0, 0, 0, 0, 0);
    b6_state = B6_READY; b6t("GROUP_SELECT_LT E003 -> silent", f, 11, 0, -1);
    b6_state = B6_ID; b6_count = 2;
    B6F(0x09); b6t("SUCCESS with COUNT 2 -> silent", f, 1, 0, -1); b6t_chk("SUCCESS decrements COUNT", b6_count == 1);
    b6t("SUCCESS with COUNT 1 -> UID", f, 1, U, 8);
    B6F(0x15); b6t("RESEND with COUNT 0 -> UID", f, 1, U, 8);
    b6_count = 3; B6F(0x08); b6t("FAIL with COUNT 3 -> silent", f, 1, 0, -1); b6t_chk("FAIL increments COUNT", b6_count == 4);
    b6_count = 0;
    B6F(0x0B); B6ID(1); f[9] = 0x00;
    b6t("DATA_READ addr 0 -> UID bytes", f, 10, U, 8); b6t_chk("DATA_READ -> DATA_EXCHANGE", b6_state == B6_DE && b6_desb);
    B6F(0x0C); B6ID(1); f[1] ^= 1u; f[9] = 0x00;
    b6t("READ with another UID -> silent", f, 10, 0, -1);
    B6F(0x0C); B6ID(1); f[9] = 0xE0;
    b6t("READ address E0 -> silent", f, 10, 0, -1);
    B6F(0x0D); B6ID(1); f[9] = 0x20; f[10] = 0x5A; e[0] = 0x00;
    b6t("WRITE 20 = 5A -> ACKNOWLEDGE", f, 11, e, 1); b6t_chk("WRITE stored, WRITE_OK", b6_mem[0x20] == 0x5A && b6_wok);
    B6F(0x12); B6ID(1); f[9] = 0x20; e[0] = 0x5A;
    b6t("READ_VERIFY 20 -> 5A", f, 10, e, 1);
    B6F(0x0D); B6ID(1); f[9] = 0x00; f[10] = 0xFF; e[0] = 0xFF;
    b6t("WRITE to a locked UID byte -> ERROR", f, 11, e, 1); b6t_chk("locked byte unchanged, WRITE_OK clear", b6_mem[0] == 0xE0 && !b6_wok);
    B6F(0x11); B6ID(1); f[9] = 0x00; e[0] = 0xFF;
    b6t("QUERY_LOCK 00 (locked, WRITE_OK clear) -> ERROR_NOK FF", f, 10, e, 1);
    B6F(0x11); B6ID(1); f[9] = 0x21; e[0] = 0x00;
    b6t("QUERY_LOCK 21 (open, WRITE_OK clear) -> ACKNOWLEDGE_NOK 00", f, 10, e, 1);
    B6F(0x0C); B6ID(1); f[9] = 0x30; for (int i = 0; i < 8; i++) e[i] = 0;
    b6t("READ 30 (marks it lockable)", f, 10, e, 8);
    B6F(0x0F); B6ID(1); f[9] = 0x30; e[0] = 0x00;
    b6t("LOCK 30 after READ 30 -> ACKNOWLEDGE", f, 10, e, 1); b6t_chk("byte 30 locked", b6_locked(0x30));
    B6F(0x0F); B6ID(1); f[9] = 0x31;
    b6t("LOCK 31 not lockable -> ACKNOWLEDGE_NOK", f, 10, e, 1); b6t_chk("byte 31 still open", !b6_locked(0x31));
    B6F(0x1B); B6ID(1); f[9] = 0x40; f[10] = 0xF0; f[11] = 0x11; f[12] = 0x22; f[13] = 0x33; f[14] = 0x44; e[0] = 0x00;
    b6t("WRITE4BYTE 40 -> ACKNOWLEDGE", f, 15, e, 1);
    B6F(0x1D); B6ID(1); f[9] = 0x40; e[0] = 0x11; e[1] = 0x22; e[2] = 0x33; e[3] = 0x44;
    b6t("READ_VERIFY_4BYTE 40 -> 11223344", f, 10, e, 4);
    B6F(0x1B); B6ID(1); f[9] = 0x41; f[10] = 0xF0;
    b6t("WRITE4BYTE on 41 (not on 4) -> silent", f, 15, 0, -1);
    B6F(0x51); B6ID(1); f[9] = 0x00; f[10] = 0x01;
    for (int i = 0; i < 8; i++) e[i] = U[i];
    e[8] = 0; e[9] = 0; e[10] = 0; e[11] = 2; e[12] = 0xFF; e[13] = 0xFF; e[14] = 0xFF; e[15] = 0xFF;
    b6t("READ_VARIABLE 0, 2 blocks -> 16 bytes", f, 11, e, 16);
    B6F(0x52); B6ID(1); f[9] = 0x00; e[0] = (uint8_t)(b6_flags());
    b6t("READ_PORT 0 -> flags", f, 10, e, 1);
    B6F(0x0A); b6t("INITIALIZE -> silent", f, 1, 0, -1); b6t_chk("INITIALIZE -> READY, DE_SB clear", b6_state == B6_READY && !b6_desb);
    B6F(0x17, 0x00, 0x00); b6t("GROUP_SELECT_EQ_FLAGS mask 0 -> UID", f, 3, U, 8);
    B6F(0x0E, 0x50, 0x77); b6t("WRITE_MULTIPLE 50 = 77 -> silent", f, 3, 0, -1); b6t_chk("WRITE_MULTIPLE stored", b6_mem[0x50] == 0x77);
    B6F(0x13, 0x50, 0x77); b6t("MULTIPLE_UNSELECT 50 77 -> silent", f, 3, 0, -1); b6t_chk("-> READY", b6_state == B6_READY);
#undef B6F
#undef B6ID
    for (uint32_t i = 0; i < B6_MEM; i++) b6_mem[i] = save[i];
    for (uint32_t i = 0; i < sizeof b6_lockb; i++) b6_lockb[i] = save[B6_MEM + i];
    b6_state = s_state; b6_count = s_count; b6_desb = s_desb; b6_wok = s_wok; g_b6_dirty = s_dirty; b6_lockable = s_lockable;
    log_begin(); log_s(b6t_fail ? "6B COMMANDS FAIL " : "6B COMMANDS PASS "); log_u(b6t_pass); log_s(" passed, "); log_u(b6t_fail); log_s(" failed\r\n");
}

/* "B t": synthetic frames through b6_edge / b6_check (both delimiters, every command length) */
COLD static void b6_selftest(void){
    static const uint8_t codes[] = { 0x00, 0x05, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x11, 0x13, 0x15, 0x17, 0x1B, 0x1C, 0x1D, 0x51, 0x52 };
    uint32_t pass = 0, fail = 0, seed = 12345u;
    uint8_t was_listen = b6_listen; b6_listen = 1;      /* decode only: random frames must not act */
    g_trace_n = TRACE_N + 1u;                           /* the scratch is the trace buffer */
    scratch_taken();
    g_selftest = 1;
    for (uint32_t del = 1; del <= 2u; del++)
        for (uint32_t ci = 0; ci < sizeof codes; ci++)
            for (uint32_t rep = 0; rep < 4u; rep++){
                uint8_t fr[20]; uint32_t n = 1u + (uint32_t)b6_len(codes[ci]);
                fr[0] = codes[ci];
                for (uint32_t i = 1; i < n; i++){ seed = seed * 1103515245u + 12345u; fr[i] = (uint8_t)(seed >> 16); }
                uint16_t c = b6_crc(fr, n); fr[n] = (uint8_t)(c >> 8); fr[n + 1] = (uint8_t)c; n += 2u;
                /* NRZ half-bits: carrier, preamble, delimiter, data; falls at 1 -> 0 */
                uint8_t *hb = SCRATCH;                          /* 48 + 18 + 11 + 2*8*20 + 8 = 405 */
                uint32_t m = 0;
                for (int i = 0; i < 40; i++) hb[m++] = 1;
                for (int i = 0; i < 9; i++){ hb[m++] = 0; hb[m++] = 1; }
                const char *dl = (del == 2u) ? "11011100101" : "1100111010";
                while (*dl) hb[m++] = (uint8_t)(*dl++ - '0');
                for (uint32_t i = 0; i < 8u * n; i++){ uint8_t b = (fr[i >> 3] >> (7u - (i & 7u))) & 1u; hb[m++] = b; hb[m++] = (uint8_t)!b; }
                for (int i = 0; i < 8; i++) hb[m++] = 1;
                uint32_t h = (2125u * (90u + rep * 7u)) / 100u;              /* 11.25 .. 13.9 us half-bits */
                b6_hunt(); b6_have = 0; b6_got_n = 0;
                uint32_t t = 0;
                for (uint32_t i = 1; i < m; i++){
                    t = 1000000u + i * h;
                    if (hb[i - 1] && !hb[i]) b6_edge(t + ((i * 7u) % 5u) * 40u);   /* +-0.1 us jitter */
                }
                for (uint32_t k = 0; k < 8u && b6_st == B6_DATA; k++) b6_check(t + k * h);
                uint8_t ok = b6_got_n == n && b6_got_ok && b6_got_del == del;
                for (uint32_t i = 0; ok && i < n; i++) ok = b6_got[i] == fr[i];
                if (ok) pass++; else fail++;
            }
    b6_listen = was_listen; b6_hunt(); b6_have = 0;
    g_selftest = 0;
    log_begin(); log_s(fail ? "6B RECEIVER FAIL " : "6B RECEIVER PASS "); log_u(pass); log_s(" passed, "); log_u(fail); log_s(" failed\r\n");
    b6_cmdtest();
    g_selftest = 0;
}

/* ---------------- self-test ("t" on the console) ----------------
 * Builds reader commands bit by bit, turns them into PIE edge timestamps and feeds them to
 * rx_edge() - the path the comparator feeds - with transmission off and replies captured.
 * The captured level streams are decoded with gen2.c's Miller decoder (code written for the
 * monitor, independent of the encoder) and the reply contents checked. It exercises receiver
 * framing, every command handler including BlockWrite / BlockErase, and the Miller-2/4/8 encoders.
 * It is a check of the firmware against my reading of the standard, not of interoperability.
 * The tag image is saved first and restored after; nothing is transmitted or written to flash. */
#define ST_TARI  (125u * CYC_US / 10u)                  /* 12.5us data-0 */
#define ST_DATA1 (219u * CYC_US / 10u)                  /* 1.75 Tari */
#define ST_IV0   (1875u * CYC_US / 100u)                /* delimiter + data-0 high part */
#define ST_RTCAL (ST_TARI + ST_DATA1)
#define ST_TRCAL (100u * CYC_US)                        /* DR 64/3 -> BLF 213 kHz */
#define g_stb (SCRATCH + 0)                                /* 200 bytes */
static size_t   g_stn;
static uint32_t g_st_pass, g_st_fail;
static const char *g_st_why[10];
static uint8_t  g_st_link[10];
static uint8_t  g_st_cur;
COLD static void st_put(uint32_t v, int len){ for (int i = len - 1; i >= 0; i--) g_stb[g_stn++] = (uint8_t)((v >> i) & 1u); }
COLD static void st_crc16(void){ uint16_t c = (uint16_t)~crc16_bits(g_stb, g_stn); st_put(c, 16); }
COLD static void st_crc5(void){                              /* CRC-5 over the 17 Query bits so far */
    uint8_t c = 0x09;
    for (size_t i = g_stn - 17u; i < g_stn; i++){
        uint8_t x = (uint8_t)(((c >> 4) ^ g_stb[i]) & 1u); c = (uint8_t)((c << 1) & 0x1Fu); if (x) c ^= 0x09u;
    }
    st_put(c, 5);
}
/* The frames the test sends over and over (bit for bit what was written out at each use until 2026-11-23). */
COLD static void st_query(uint32_t m, uint32_t trext, uint32_t sel){   /* Query: 1000 DR M TRext Sel Session Target Q CRC-5 */
    g_stn = 0; st_put(8, 4); st_put(1, 1); st_put(m, 2); st_put(trext, 1); st_put(sel, 2); st_put(0, 2); st_put(0, 1); st_put(0, 4); st_crc5();
}
COLD static void st_tail(uint32_t h){ st_put(h, 16); st_crc16(); }                          /* handle + CRC-16 */
COLD static void st_reqrn(uint32_t rn){ g_stn = 0; st_put(0xC1, 8); st_tail(rn); }          /* Req_RN */
COLD static void st_ack(uint32_t rn){ g_stn = 0; st_put(1, 2); st_put(rn, 16); }            /* ACK */
COLD static void st_select(uint32_t target, uint32_t action, uint32_t ptr, uint32_t len){   /* Select up to the mask (EPC bank) */
    g_stn = 0; st_put(0xA, 4); st_put(target, 3); st_put(action, 3); st_put(1, 2); st_put(ptr, 8); st_put(len, 8);
}
COLD static void st_check(uint8_t ok, const char *why){
    if (ok){ g_st_pass++; return; }
    if (g_st_fail < 10u){ g_st_why[g_st_fail] = why; g_st_link[g_st_fail] = g_st_cur; }
    g_st_fail++;
}
/* Feed the command in g_stb as edges; returns 1 if the tag replied. */
/* First edge of the next synthetic frame: in the past (so reply waits end at once) AND a clear gap
 * after the last edge fed. It used to be only "in the past": when the previous frame had ended more
 * recently than that, the new start lay before it and the interval wrapped to a huge gap - a
 * delimiter by luck, and a misframe had the real spacing fallen 0-111 us past the frame length. */
#define ST_GAP (300u * CYC_US)                          /* > the delimiter threshold (~111 us here) */
static uint32_t st_t_last = 0;                          /* the last edge fed to rx_edge by the test */
COLD static uint32_t st_start(uint32_t total){
    for (;;){
        uint32_t t = TIM2->CNT - total - 200u * CYC_US;
        if ((int32_t)(t - st_t_last) >= (int32_t)ST_GAP) return t;
    }
}
COLD static uint8_t st_send(uint8_t query){
    uint32_t total = ST_IV0 + ST_RTCAL + (query ? ST_TRCAL : 0u);
    for (size_t i = 0; i < g_stn; i++) total += g_stb[i] ? ST_DATA1 : ST_TARI;
    uint32_t t = st_start(total);
    g_st_n = 0;
    rx_edge(t);                                         /* falling edge of the delimiter */
    t += ST_IV0;   rx_edge(t);
    t += ST_RTCAL; rx_edge(t);
    if (query){ t += ST_TRCAL; rx_edge(t); }
    for (size_t i = 0; i < g_stn; i++){ t += g_stb[i] ? ST_DATA1 : ST_TARI; rx_edge(t); }
    st_t_last = t;
    return g_st_n != 0;
}
/* A Select is handled when the next frame starts: one edge after a gap makes the receiver
 * close the frame it has, as the next command's delimiter would. */
COLD static void st_flush(void){ uint32_t t = st_start(0); rx_edge(t); st_t_last = t; }
/* Two commands back to back: the frame in `first` (no TRcal), then the one in g_stb (`query`:
 * with TRcal) whose delimiter comes `gap` after the first frame's last edge - the spacing a reader
 * really uses, not the long pause st_send() leaves. Returns 1 if the tag replied to the second. */
COLD static uint32_t st_frame_len(const uint8_t *b, size_t n, uint8_t query){
    uint32_t t = ST_IV0 + ST_RTCAL + (query ? ST_TRCAL : 0u);
    for (size_t i = 0; i < n; i++) t += b[i] ? ST_DATA1 : ST_TARI;
    return t;
}
COLD static uint8_t st_send_pair(const uint8_t *first, size_t n1, uint32_t gap, uint8_t query){
    uint32_t t = st_start(st_frame_len(first, n1, 0) + gap + st_frame_len(g_stb, g_stn, query));
    g_st_n = 0;
    rx_edge(t); t += ST_IV0; rx_edge(t); t += ST_RTCAL; rx_edge(t);
    for (size_t i = 0; i < n1; i++){ t += first[i] ? ST_DATA1 : ST_TARI; rx_edge(t); }
    t += gap; rx_edge(t); t += ST_IV0; rx_edge(t); t += ST_RTCAL; rx_edge(t);
    if (query){ t += ST_TRCAL; rx_edge(t); }
    for (size_t i = 0; i < g_stn; i++){ t += g_stb[i] ? ST_DATA1 : ST_TARI; rx_edge(t); }
    st_t_last = t;
    return g_st_n != 0;
}
/* Decode the captured reply (Miller links only); returns payload bits, without the dummy 1. */
COLD static size_t st_decode(uint8_t *bits, size_t cap){
    if (!g_st_n || g_prep_m == 0) return 0;
    uint32_t cyc = 1u << g_prep_m;
    uint32_t off = ((g_st_trext ? 16u : 4u) * cyc + 6u * cyc) * 2u;
    if (g_st_n < off + 1u + 2u * cyc) return 0;
    uint32_t n = g_st_n - 1u;                           /* trailing idle byte */
    /* The decoder compares two half-bits of each symbol, so it reads the stream bytes as they are
     * (OPEN/SHORT is the inverse of level 0/1, which cancels in the comparison). */
    size_t nb = gen2_miller_decode(g_st_buf + off, n - off, g_prep_m, bits, cap);
    return nb ? nb - 1u : 0u;
}
COLD static uint32_t st_val(const uint8_t *b, size_t at, size_t len){ return bv(b, at, len); }
/* A reply that carries data, the handle and a CRC-16: decode, check CRC and handle. */
COLD static size_t st_reply(uint8_t *rb, size_t cap, uint16_t handle, const char *what){
    size_t nb = st_decode(rb, cap);
    st_check(nb >= 32u, what);
    if (nb < 32u) return 0;
    st_check(crc16_bits(rb, nb) == 0x1D0Fu, "reply CRC-16");
    st_check(st_val(rb, nb - 32u, 16) == handle, "reply handle");
    return nb;
}
COLD static void st_link(uint8_t m, uint8_t trext){
    uint8_t *rb = SCRATCH + 200; const size_t rbn = 560;                        /* 560: a 496-bit EPC reply decodes to 528 bits */
    size_t nb;
    g_st_cur = (uint8_t)((m << 1) | trext);
    tag_power_reset();
    g_reserved[0] = 0x0BAD; g_reserved[1] = 0xF00D;     /* kill password */
    g_reserved[2] = 0x1122; g_reserved[3] = 0x3344;     /* access password */
    for (int i = 0; i < 5; i++) g_lock[i] = 0;
    for (uint32_t i = 0; i < USER_WORDS_MAX; i++) g_user[i] = 0;
    g_tid_len = 4; g_user_len = 8;
    g_killed = 0;

    /* Query: 1000 DR M TRext Sel Session Target Q CRC-5 (not checked by the tag) */
    st_query(m, trext, 0);
    st_check(st_send(1), "RN16 reply to Query Q=0");
    nb = st_decode(rb, rbn);
    st_check(nb == 16u && st_val(rb, 0, 16) == g_sent_rn16, "RN16 decodes to the RN16 sent");
    uint16_t rn = g_sent_rn16;

    st_ack(rn);            /* ACK */
    uint8_t got = st_send(0);
    st_check(got, "PC+EPC reply to ACK");
    if (got){
        nb = st_decode(rb, rbn);
        st_check(nb == 16u + 8u * g_cfg.epc_len + 16u && crc16_bits(rb, nb) == 0x1D0Fu, "EPC reply length + CRC");
        st_check(st_val(rb, 0, 16) == g_cfg.pc && st_val(rb, 16, 8) == g_cfg.epc[0], "EPC reply PC + first byte");
    }

    st_reqrn(rn);   /* Req_RN -> handle */
    st_check(st_send(0), "handle reply to Req_RN");
    nb = st_decode(rb, rbn);
    st_check(nb == 32u && crc16_bits(rb, nb) == 0x1D0Fu && st_val(rb, 0, 16) == g_handle, "handle decodes, CRC ok");
    uint16_t h = g_handle;
    st_check(g_state == ST_OPEN, "open state (access password set)");

    g_stn = 0; st_put(0xC2, 8); st_put(2, 2); st_put(0, 8); st_put(4, 8); st_tail(h);   /* Read TID */
    st_check(st_send(0), "Read reply");
    nb = st_reply(rb, rbn, h, "Read reply length");
    st_check(nb == 1u + 64u + 32u && rb[0] == 0 && st_val(rb, 1, 16) == g_tid[0] && st_val(rb, 49, 16) == g_tid[3], "Read returns the TID");

    /* Access (two halves, each cover-coded with a fresh Req_RN) -> secured */
    for (int half = 0; half < 2; half++){
        st_reqrn(h); st_send(0);
        uint16_t pw = half ? g_reserved[3] : g_reserved[2];
        g_stn = 0; st_put(0xC6, 8); st_put(pw ^ g_cover, 16); st_tail(h);
        st_check(st_send(0), "Access reply");
        st_reply(rb, rbn, h, "Access reply length");
    }
    st_check(g_state == ST_SECURED, "Access with the right password -> secured");

    st_reqrn(h); st_send(0);      /* Write USER[0] = 1234 */
    g_stn = 0; st_put(0xC3, 8); st_put(3, 2); st_put(0, 8); st_put(0x1234u ^ g_cover, 16); st_tail(h);
    st_check(st_send(0), "Write reply");
    nb = st_reply(rb, rbn, h, "Write reply length");
    st_check(nb == 33u && rb[0] == 0 && g_user[0] == 0x1234u, "Write stored the word");

    g_stn = 0; st_put(0xC7, 8); st_put(3, 2); st_put(2, 8); st_put(3, 8);   /* BlockWrite USER[2..4] */
    st_put(0xA1A1, 16); st_put(0xA2A2, 16); st_put(0xA3A3, 16); st_tail(h);
    st_check(st_send(0), "BlockWrite reply");
    nb = st_reply(rb, rbn, h, "BlockWrite reply length");
    st_check(g_user[2] == 0xA1A1u && g_user[3] == 0xA2A2u && g_user[4] == 0xA3A3u, "BlockWrite stored 3 words");

    g_stn = 0; st_put(0xC8, 8); st_put(3, 2); st_put(2, 8); st_put(2, 8); st_tail(h);   /* BlockErase USER[2..3] */
    st_check(st_send(0), "BlockErase reply");
    st_reply(rb, rbn, h, "BlockErase reply length");
    st_check(g_user[2] == 0 && g_user[3] == 0 && g_user[4] == 0xA3A3u, "BlockErase cleared 2 words only");

    g_stn = 0; st_put(0xC5, 8); st_put(0x003, 10); st_put(0x002, 10); st_tail(h);      /* Lock User */
    st_check(st_send(0), "Lock reply");
    st_reply(rb, rbn, h, "Lock reply length");
    st_check(g_lock[LK_USER] == 2u, "Lock set the User pwd-write bit");

    /* Kill: two halves; a wrong password must get no reply to the second half */
    for (int half = 0; half < 2; half++){
        st_reqrn(h); st_send(0);
        uint16_t pw = half ? 0x0000u : g_reserved[0];
        g_stn = 0; st_put(0xC4, 8); st_put(pw ^ g_cover, 16); st_put(0, 3); st_tail(h);
        uint8_t r = st_send(0);
        st_check(half ? !r : r, half ? "no reply to Kill with a wrong password" : "reply to the first Kill half");
    }
    st_check(!g_killed, "wrong kill password did not kill");

    /* Select: SL asserted on a match, cleared on a miss; Query Sel=SL follows it */
    for (int pass = 0; pass < 2; pass++){
        st_select(4, 0, 0x10, 16);   /* mask = PC word */
        st_put(pass ? (uint32_t)(g_cfg.pc ^ 1u) : g_cfg.pc, 16); st_put(0, 1); st_crc16();
        st_send(0);
        st_query(m, trext, 3);
        uint8_t r = st_send(1);
        st_check(pass ? !r : r, pass ? "Select miss -> no reply to Query Sel=SL" : "Select match -> reply to Query Sel=SL");
    }

    /* Select on the whole EPC, then the Query only 100 us after its last edge (LJYZN-105: 90 us at
     * Tari 6.25). That is under the learned frame gap (1.11 x TRcal = 111 us here) but over
     * 2 x RTcal (69 us), so the receiver must still split the frames, and the Select must be
     * decoded while it arrives (sel_bit) - decoding it at the Query's delimiter lost that Query's
     * first edges on the real link. Match asserts SL (action 0), a miss in the last mask bit clears it. */
    for (int pass = 0; pass < 2; pass++){
        uint8_t *selb = SCRATCH + 760;                  /* 200 */
        uint32_t mlen = 8u * g_cfg.epc_len;
        st_select(4, 0, 0x20, mlen);
        for (uint32_t i = 0; i < g_cfg.epc_len; i++) st_put(g_cfg.epc[i], 8);
        if (pass) g_stb[g_stn - 1u] ^= 1u;
        st_put(0, 1); st_crc16();
        size_t n1 = g_stn; for (size_t i = 0; i < n1; i++) selb[i] = g_stb[i];
        uint32_t fast0 = g_nsel_fast, sel0 = g_nselect;
        st_query(m, trext, 3);
        uint8_t r = st_send_pair(selb, n1, 100u * CYC_US, 1);
        st_check(g_nselect == sel0 + 1u && g_nsel_fast == fast0 + 1u, "Select decoded while it arrived (Query 100 us after it)");
        st_check(pass ? !r : r, pass ? "whole-EPC Select miss, Query 100 us later -> no reply"
                                     : "whole-EPC Select match, Query 100 us later -> reply");
    }

    /* CRC-5: a Query with one CRC bit flipped gets no reply */
    st_query(m, trext, 0);
    g_stb[g_stn - 1u] ^= 1u;
    st_check(!st_send(1), "Query with a CRC-5 error is ignored");

    /* Truncate: Select SL + Truncate on the first EPC word, Query Sel=SL, ACK -> 00000 + rest of EPC */
    st_select(4, 0, 0x20, 16);
    st_put((uint32_t)(g_cfg.epc[0] << 8) | g_cfg.epc[1], 16); st_put(1, 1); st_crc16();
    st_send(0);
    st_query(m, trext, 3);
    st_check(st_send(1), "RN16 after a Truncate Select");
    st_ack(g_sent_rn16);
    st_check(st_send(0), "truncated reply to ACK");
    nb = st_decode(rb, rbn);
    size_t want = 5u + 8u * g_cfg.epc_len - 16u + 16u;
    st_check(nb == want && st_val(rb, 0, 5) == 0 && crc16_bits(rb, nb) == 0x1D0Fu && st_val(rb, 5, 8) == g_cfg.epc[2],
             "truncated reply: 00000 + EPC after the mask + CRC");
    /* Truncate with Target != SL: the Select is ignored (SL stays as it is) */
    uint8_t sl_before = g_sl, s0_before = g_inv[0];     /* if processed, action 4 would set S0 to B */
    st_select(0, 4, 0x20, 0); st_put(1, 1); st_crc16();
    st_send(0); st_flush();
    st_check(g_sl == sl_before && g_inv[0] == s0_before && s0_before == 0u, "Truncate Select with Target=S0 is ignored");
    /* a normal Select ends truncation */
    st_select(4, 0, 0x20, 0); st_put(0, 1); st_crc16();
    st_send(0); st_flush();
    st_check(g_trunc == 0u, "a Select without Truncate ends truncation");

    /* Improper: a Read between the two Access halves is not executed, tag -> arbitrate */
    st_query(m, trext, 0);
    st_send(1);
    st_ack(g_sent_rn16); st_send(0);
    st_reqrn(g_sent_rn16); st_send(0);
    h = g_handle;
    st_reqrn(h); st_send(0);
    g_stn = 0; st_put(0xC6, 8); st_put(g_reserved[2] ^ g_cover, 16); st_tail(h); st_send(0);
    g_stn = 0; st_put(0xC2, 8); st_put(2, 2); st_put(0, 8); st_put(1, 8); st_tail(h);
    uint8_t r = st_send(0);
    st_check(!r && g_state == ST_ARBITRATE && !g_acc_step, "Read between Access halves is improper -> arbitrate");

    /* A 31-word (496-bit) EPC: answered in full where it fits the link, refused where it cannot */
    {
        gen2_tag_cfg_t keep = g_cfg;
        for (uint32_t i = 0; i < 62u; i++) g_cfg.epc[i] = (uint8_t)(0xA0u + i);
        g_cfg.epc_len = 62; g_cfg.pc = (uint16_t)(31u << 11); pc_fix(); g_epc_dirty = 1;
        tag_power_reset();
        st_query(m, trext, 0);
        st_send(1);
        st_ack(g_sent_rn16);
        uint8_t got = st_send(0);
        uint8_t fits = reply_levels(16u + 496u + 16u, m, trext) + 1u <= EPCLV;
        nb = got ? st_decode(rb, rbn) : 0;
        st_check(fits ? (got && nb == 528u && crc16_bits(rb, nb) == 0x1D0Fu && st_val(rb, 16, 8) == 0xA0u) : !got,
                 fits ? "496-bit EPC reply" : "496-bit EPC refused where it does not fit (Miller-8)");
        g_cfg = keep; g_epc_dirty = 1;
    }
    /* UMI: set while the tag offers User memory, and a PC write cannot clear it */
    st_check((g_cfg.pc & 0x0600u) == (g_user_len ? 0x0400u : 0u), "PC UMI bit follows User memory, XI = 0");
}
COLD static void selftest_run(void){
    g_trace_n = TRACE_N + 1u;                           /* the test's scratch is the trace buffer */
    scratch_taken();
    st_t_last = TIM2->CNT - 10000u * CYC_US;            /* no frame fed yet */
    /* save everything the test touches */
    gen2_tag_cfg_t cfg = g_cfg;
    static uint16_t res[RES_WORDS_MAX], tid[TID_WORDS_MAX], user[USER_WORDS_MAX]; uint8_t lock[5], inv[4];
    uint8_t tidlen = g_tid_len, userlen = g_user_len, reslen = g_res_len, epcmem = g_epc_mem;
    g_epc_mem = 0;                                      /* the test's EPC replies and reads assume a PC-length bank */
    for (uint32_t i = 0; i < RES_WORDS_MAX; i++) res[i] = g_reserved[i];
    for (int i = 0; i < 4; i++) inv[i] = g_inv[i];
    for (uint32_t i = 0; i < TID_WORDS_MAX; i++) tid[i] = g_tid[i];
    for (uint32_t i = 0; i < USER_WORDS_MAX; i++) user[i] = g_user[i];
    for (int i = 0; i < 5; i++) lock[i] = g_lock[i];
    fault_t faults[FK_N]; for (int i = 0; i < FK_N; i++) faults[i] = g_fault[i];
    uint8_t killed = g_killed, sl = g_sl, force = g_force, dirty = g_nv_dirty;
    uint8_t persist = g_persist, sec_active = g_sec_active; uint32_t sec_ms = g_sectimeout_ms, sec_until = g_sec_until;
    uint8_t m0 = g_prep_m, tr0 = g_prep_trext, link0 = g_have_link;
    uint32_t gap0 = g_gap_min, fire0 = g_fire_cyc, arr0 = g_arr, fus = g_fire_us;
    /* the STAT counters and the power-loss state the test moves are put back too (it used to leave
     * query / tx / select / ... inflated, fdmax_us zeroed and a pending power check cleared) */
    static volatile uint32_t *const ctr[] = { &g_nquery, &g_nqadj, &g_npor, &g_txcount, &g_nepc, &g_nflip, &g_nack,
        &g_nmatch, &g_nqrep, &g_nlate, &g_nreqrn, &g_nread, &g_nwrite, &g_naccess, &g_nlock, &g_nkill, &g_ncustom,
        &g_neas, &g_nselect, &g_nbadcrc, &g_nbadcrc5, &g_nimproper, &g_nt2, &g_nfault };
    static uint32_t ctr0[sizeof ctr / sizeof ctr[0]], rnq0[16], sel0[4];
    for (uint32_t i = 0; i < sizeof ctr / sizeof ctr[0]; i++) ctr0[i] = *ctr[i];
    for (int i = 0; i < 16; i++) rnq0[i] = g_rn_at_q[i];
    for (int i = 0; i < 4; i++) sel0[i] = g_sel_seg[i];
    uint32_t fdmax0 = g_fd_max, off0 = g_off_at, on0 = g_on_at; uint8_t pchk0 = g_power_check, onseen0 = g_on_seen;

    g_selftest = 1; g_force = 0; g_fire_us = 0; fault_clear();
    g_persist = 0; g_sectimeout_ms = 0; g_sec_active = 0;   /* the test's wrong Kill must not start a timeout */
    rx_n = 0; rx_seen = 0; rx_sync = 1; rx_expect = 0; rx_bw_pending = 0;
    g_st_pass = g_st_fail = 0;
    static const uint8_t links[4][2] = { {1, 1}, {2, 1}, {3, 1}, {2, 0} };
    for (int i = 0; i < 4; i++) st_link(links[i][0], links[i][1]);

    /* First command after the carrier comes on: the receiver is left as the carrier-wake path
     * leaves it, and the Query's delimiter is the first edge it sees (no gap before it). */
    g_st_cur = (uint8_t)((2u << 1) | 1u);
    tag_power_reset();
    rx_wake(1);
    st_query(2, 1, 0);
    st_check(st_send(1), "RN16 reply to a Query that is the first frame after carrier-on");
    rx_n = 0; rx_seen = 0; rx_sync = 1;

    /* NXP EAS_Alarm: answered from ready with the EAS bit set, at the command's link; ignored
     * with the EAS bit clear */
    {
        uint8_t *rb = SCRATCH + 960; const size_t rbn = 80;                    /* 80 */
        uint8_t psf0 = g_nxp_psf;
        g_reserved[2] = 0x1122; g_reserved[3] = 0x3344;
        for (int pass = 0; pass < 2; pass++){
            g_nxp_psf = (uint8_t)(pass == 0); tag_power_reset(); rx_n = 0; rx_seen = 0; rx_sync = 1;
            g_stn = 0; st_put(0xE004u, 16); st_put(0x1FFBu, 16); st_put(1, 1); st_put(2, 2); st_put(1, 1); st_crc16();
            uint8_t got = st_send(1);
            if (pass == 0){
                st_check(got, "EAS_Alarm answered with the EAS bit set");
                size_t nb = st_decode(rb, rbn);
                st_check(nb == 65u && rb[0] == 0 && st_val(rb, 1, 32) == g_eas_hi && st_val(rb, 33, 32) == g_eas_lo,
                         "EAS_Alarm reply: 0 header + 64-bit alarm code");
            } else st_check(!got, "EAS_Alarm ignored with the EAS bit clear");
            rx_n = 0; rx_seen = 0; rx_sync = 1;
        }
        g_nxp_psf = psf0;
    }

    /* S2 persistence across a power loss (no radio: the loss / power-up times are set directly) */
    g_persist = 1; clock_update();
    g_inv[2] = 1; g_power_check = 1; g_off_at = g_ms - 6000u; g_on_at = g_ms - 5u; g_on_seen = 1;
    tag_power_reset();                                  /* 6 s off, back 5 ms, then a short gap */
    st_check(g_inv[2] == 0, "S2 back to A after 6 s unpowered, despite a short gap after");
    g_inv[2] = 1; g_power_check = 1; g_off_at = g_ms - 2000u; g_on_at = g_ms - 1500u; g_on_seen = 1;
    tag_power_reset();                                  /* 0.5 s off */
    st_check(g_inv[2] == 1, "S2 kept over a 0.5 s power loss");
    g_inv[2] = 1; g_power_check = 1; g_off_at = g_ms - 11000u; g_on_at = g_ms - 10000u; g_on_seen = 1;
    tag_power_reset();                                  /* 1 s off, then 10 s powered */
    st_check(g_inv[2] == 1, "S2 kept over 1 s off followed by 10 s powered");
    g_persist = 0;
    g_selftest = 0;
    for (uint32_t i = 0; i < sizeof ctr / sizeof ctr[0]; i++) *ctr[i] = ctr0[i];
    for (int i = 0; i < 16; i++) g_rn_at_q[i] = rnq0[i];
    for (int i = 0; i < 4; i++) g_sel_seg[i] = sel0[i];
    g_fd_max = fdmax0; g_off_at = off0; g_on_at = on0; g_power_check = pchk0; g_on_seen = onseen0;

    /* put it all back; the next real Query re-learns the link */
    g_cfg = cfg;
    for (uint32_t i = 0; i < RES_WORDS_MAX; i++) g_reserved[i] = res[i];
    for (int i = 0; i < 4; i++) g_inv[i] = inv[i];
    g_res_len = reslen; g_epc_mem = epcmem;
    for (uint32_t i = 0; i < TID_WORDS_MAX; i++) g_tid[i] = tid[i];
    for (uint32_t i = 0; i < USER_WORDS_MAX; i++) g_user[i] = user[i];
    g_tid_len = tidlen; g_user_len = userlen;
    for (int i = 0; i < 5; i++) g_lock[i] = lock[i];
    for (int i = 0; i < FK_N; i++) g_fault[i] = faults[i];
    g_killed = killed; g_sl = sl; g_force = force; g_nv_dirty = dirty; g_fire_us = fus;
    g_persist = persist; g_sectimeout_ms = sec_ms; g_sec_active = sec_active; g_sec_until = sec_until;
    g_prep_m = m0; g_prep_trext = tr0; g_have_link = link0; g_gap_min = gap0; g_fire_cyc = fire0; g_arr = arr0;
    g_state = ST_READY; g_awaiting = 0; g_prep_ok = 0; g_epc_dirty = 1;
    rx_n = 0; rx_seen = 0; rx_sync = 0; rx_expect = 0; rx_bw_pending = 0;
    TIM2->SR = 0;
    if (link0){ prep_epc(); prep_dyn_head(); }

    log_begin();
    log_s("SELFTEST "); log_s(g_st_fail ? "FAIL " : "PASS "); log_u(g_st_pass); log_s(" passed, "); log_u(g_st_fail);
    log_s(" failed (links: Miller-2/4/8 with pilot, Miller-4 without)\r\n");
    static const char *const lname[8] = { "?", "?", "M2", "M2+pilot", "M4", "M4+pilot", "M8", "M8+pilot" };
    for (uint32_t i = 0; i < g_st_fail && i < 10u; i++){
        log_s("SELFTEST failed: "); log_s(g_st_why[i]); log_s(" ["); log_s(lname[g_st_link[i] & 7u]); log_s("]\r\n");
    }
}

static void weak_seen(uint16_t pk, uint16_t base){
    if (pk <= base) return;
    uint32_t d = (uint32_t)(pk - base);
    if (d > g_weak_max) g_weak_max = d;
    clock_update();
    if (g_weak_max >= g_floor / 4u && g_ms - g_weak_at >= 500u){
        ev_lvl_begin(1); log_s("WEAK carrier: peak "); log_u(g_weak_max); log_s(" above idle, floor ");
        log_u(g_floor); log_s(" - too weak to receive\r\n");
        g_weak_max = 0; g_weak_at = g_ms;
    }
}
/* A stored threshold is set at 40% of the carrier it was measured on. Reuse it only while it is
 * 25-55% of the carrier now there: at 74% (set at 22 dBm, used at 18) the YRM100's PIE dips were
 * cut short. */
static uint8_t thr_fits(uint16_t q, uint16_t base){
    uint32_t c = (q > base) ? (uint32_t)(q - base) : 0u, t = (g_thr > base) ? (uint32_t)(g_thr - base) : 0u;
    return c * 55u >= t * 100u && c * 25u <= t * 100u;
}
int main(void){
    board_init();
    tx_init();
    uart_rx_init();
    MOD_OPEN();
    g_flash_id = board_flash_id();
#ifdef FW_TEST_NOFLASH                                    /* test: behave as a board without an SPI flash */
    g_flash_id = 0;
#endif
    uart_puts("\r\nUHFTAG g431 STEP7: Gen2 tag emulator (inventory, Select, access + vendor commands, faults, self-test, NV image), board " BOARD_NAME ".\r\n");

    eas_code_default();
    b6_factory();
    b6nv_load();                                       /* 6B image and the protocol mode */
    ui_init();
    uint8_t had_nv = nv_load();
    fl_init();
    /* USB last: usb_init() turns on the D+ pull-up, and from then on the host expects answers. The
     * rev2 flash-log scan above (4096 sector headers, ~50-100 ms) used to run after it; a phone
     * (Android, cold plug-in on OTG) then gave up enumerating, while Windows retried until it worked. */
    usb_init();
    clock_update(); g_usbw_t0 = g_ms;                  /* usb_watch: 1.5 s from now */
    if (g_thr_ok) dac3_set(g_thr);                    /* first command after power-up: no measurement needed */
    log_begin(); log_s(had_nv ? "NV image loaded\r\n" : "NV empty: factory tag\r\n");
    ev_begin(); log_s("BOOT (flash log page "); log_u(g_fl_pg); log_s(" offset "); log_u(g_fl_off); log_s(") board " BOARD_NAME "\r\n");
    /* An image built for the other board: the log flash on PA4-PA7 is the one difference the MCU
     * can see, so say so where the console shows it instead of misbehaving quietly. */
    if ((g_flash_id != 0u) != (BOARD_SPI_FLASH != 0)){
        log_begin(); log_s("WARNING: image built for board " BOARD_NAME " but ");
        log_s(g_flash_id ? "an SPI flash answers (rev2 board?)" : "no SPI flash answers (rev1 board?)");
        log_s(" - rebuild with: build.sh tag flash "); log_s(g_flash_id ? "rev2" : "rev1"); log_s("\r\n");
    }
    uint16_t base = adc_mean(8192);
    g_idle = base;
    ev_begin(); log_s("IDLE "); log_u(base); log_s(" counts, gain "); log_s(gain_name(base)); log_s("\r\n");
    comp1_init();
    tim2_ic_init();

    uint8_t cal = 0;
    rx_idle_t = TIM2->CNT;

    for (;;){
        log_pump();
#ifdef FW_TEST_HANG                                          /* update test: hang before confirming */
        if (g_ms >= 1000u) for (;;) { }
#endif
        if (!g_fw_confirmed && g_ms >= FW_CONFIRM_MS) fw_confirm();
        ui_poll();
        if (g_up && g_ms - g_up_t > 10000u){ up_end(); ev_begin(); log_s("FW update abandoned: no data for 10 s\r\n"); }
        /* USB between frames too, not only in quiet air: with a reader that keeps talking, the
         * quiet-air gaps alone drained it too slowly (a dump right after a Kill came back empty
         * within a tool's 0.8 s). Never inside a frame or with an edge waiting; each call is a
         * couple of us and the edge timestamps come from the capture unit anyway. */
        if (rx_n == 0 && !(TIM2->SR & TIM_SR_CC1IF_Msk)) usb_pump();
        fl_service();                                       /* rev2: one small step of the SPI log writer */
        clock_update();
        if (TIM2->SR & TIM_SR_CC1OF){                       /* an edge was lost */
            g_novf++; TIM2->SR = ~TIM_SR_CC1OF;
            /* reported at quiet air: printing here made the next edges late as well */
            if (!g_lost_n){ g_lost_ms = g_ms; g_lost_rxn = (uint16_t)rx_n; g_lost_cal = cal; }
            if (!g_sniff) g_lost_n++;     /* sniffing: expected while a capture is dumped - counted in
                                           * overcapture= only, an EDGE LOST line each time buried the log */
        }
        if (g_trace_n == TRACE_N){ trace_dump(); cal = 0; }
        if (!cal){
            /* Edges already arriving on the last threshold mean a reader is talking: start
             * receiving at once with that threshold. The ADC level check below works in 1 ms
             * slices, and with weak coupling the carrier can hover near its detection level for
             * 10 ms or more - the first commands after a pause were lost that way. */
            /* Only if the carrier is close to the level the threshold was set for (a quick
             * ~0.1 ms look): a different reader or power needs a new threshold - one set on a
             * weak carrier misses the modulation dips of a strong one. */
            uint8_t measure = 0;
            if (g_thr_ok && (TIM2->SR & TIM_SR_CC1IF_Msk)){
                uint16_t q = adc_peak(300);
                if (thr_fits(q, base)){
                    TIM2->SR = ~TIM_SR_CC1OF;
                    rx_wake(0);                             /* a command is already under way */
                    cal = 1; g_ncal_reuse++; g_rx_pk = 0;
                    ev_begin(); log_s("CAL reused thr="); log_u(g_thr); log_s(" (carrier "); log_u(q);
                    log_s(", was "); log_u(g_thr_pk); log_s(")\r\n");
                    continue;
                }
                measure = 1;                                /* level changed: measure it now */
            }
            /* No carrier yet: look in ~1 ms slices so the log keeps draining and the console
             * stays live, then take the full-length measurement once something is there. The
             * slice stops at the first edge (handled above on the next pass) once a threshold
             * exists; before the first measurement there is nothing to reuse. */
            uint16_t pk0 = measure ? 0u : (g_thr_ok ? adc_peak_or_edge(2000) : adc_peak(2000));
            if (!measure && pk0 < base + g_floor){
                if (pk0) weak_seen(pk0, base);              /* 0: stopped at an edge, no level */
                co_flush();
                for (int i = 0; i < 8 && deferred_log_one(); i++) { }
                console_poll();
                /* flash save stalls the CPU ~22 ms: only with no edges arriving either */
                if (g_nv_dirty && !(TIM2->SR & TIM_SR_CC1IF_Msk)) nv_save();
                if (g_b6_dirty && !(TIM2->SR & TIM_SR_CC1IF_Msk)) b6nv_save();
                b6nv_erase_spare();
                if (g_proto && b6_desb && (TIM2->CNT - rx_idle_t) > 3000000u * CYC_US) b6_desb = 0;   /* tDE_SB */
                if (g_fl_on && !(TIM2->SR & TIM_SR_CC1IF_Msk)) fl_flush();
                nv_erase_spare();                           /* carrier gone > 1 s: an erase is safe */
                continue;
            }
            /* Carrier just appeared, at a level close to the one the current (or stored) threshold
             * was set for: start receiving now instead of spending another ms measuring - this is
             * what lets the first command after power-up through. */
            if (!measure && g_thr_ok && thr_fits(pk0, base)){
                uint8_t quiet = !(TIM2->SR & TIM_SR_CC1IF_Msk);
                TIM2->SR = 0;
                rx_wake(quiet);
                cal = 1; g_ncal_reuse++; g_rx_pk = 0;
                ev_begin(); log_s("CAL reused thr="); log_u(g_thr); log_s(" (carrier "); log_u(pk0);
                log_s(", was "); log_u(g_thr_pk); log_s(")\r\n");
                continue;
            }
            /* Otherwise measure its level over ~1 ms: it is steady until the first command, and
             * the FM-5XX sends its Query within a few ms - a 4 ms measurement missed it. */
            uint16_t pk = adc_peak(2000);
            if (pk < base + g_floor){
                weak_seen(pk, base);
                /* Too weak to receive. Drop the edges that brought us here (comparator noise as a
                 * reader switches its carrier) - left set, they sent every pass straight back into
                 * this measurement and the console and log stopped. */
                TIM2->SR = 0;
                co_flush();
                console_poll();
                continue;
            }
            uint16_t thr = (uint16_t)(base + ((pk - base) * 2u) / 5u);
            dac3_set(thr); g_thr = thr; g_thr_pk = pk; g_thr_ok = 1;
            /* keep it with the image so the first command after power-up can be received at
             * once; only when it moved a lot, so ordinary drift does not cause flash writes */
            if (!g_thr_saved_pk || pk < g_thr_saved_pk / 2u || pk > 2u * (uint32_t)g_thr_saved_pk) g_nv_dirty = 1;
            uint8_t quiet = !(TIM2->SR & TIM_SR_CC1IF_Msk);
            TIM2->SR = 0; rx_wake(quiet);
            ev_begin(); log_s("CAL pk="); log_u(pk); log_s(" thr="); log_u(thr); log_s("\r\n");
            cal = 1; g_rx_pk = 0;
        }
        if (g_sniff && sn_eq_r != sn_eq_w) sn_poll_edge();    /* replaying queued edges: keep live ones
                                                               * in order behind them (the timer holds one) */
        if (sn_eq_r != sn_eq_w || (TIM2->SR & TIM_SR_CC1IF_Msk)){
            uint32_t ts;                                    /* edges the sniffer queued come first */
            if (sn_eq_r != sn_eq_w){ ts = sn_eq[sn_eq_r]; sn_eq_r = (uint8_t)((sn_eq_r + 1u) % SN_EQ); }
            else ts = TIM2->CCR1;
            sn_edge_ts = ts;
            if (g_proto){ rx_idle_t = ts; rx_por_done = 0; b6_por_done = 0; b6_edge(ts); }
            else rx_edge(ts);
        } else {
            uint32_t idle = TIM2->CNT - rx_idle_t;
            if (g_proto){
                b6_poll(TIM2->CNT);
                if (!b6_por_done && idle > b6_por_ms * 1000u * CYC_US && !(COMP1->CSR & COMP_CSR_VALUE)){ b6_power_reset(); b6_por_done = 1; }
            }
            /* T2 (Table 6.16 note 2): a tag that replied in reply / acknowledged and hears nothing
             * for T2(max) goes back to arbitrate, so a late ACK finds it no longer listening. */
            if (g_t2_armed && g_t2_tpri && (TIM2->CNT - g_txend) > g_t2_tpri * 2u * (g_arr + 1u)){
                g_t2_armed = 0;
                if (g_state == ST_REPLY || g_state == ST_ACKED){
                    g_state = ST_ARBITRATE; g_awaiting = 0; g_nt2++;
                    if (g_verbose >= 2u){ ev_lvl_begin(2); log_s("T2 expired -> arbitrate\r\n"); }
                }
            }
            /* Follow the carrier while receiving. The threshold is set from a ~1 ms look when the
             * carrier appears; a reader that ramps its carrier up (or switches it off between
             * commands, like the LJYZN-105) can be caught mid-ramp, and reusing that low threshold
             * left its PIE dips - not going all the way down - above it: pairs of edges were lost,
             * Selects read as all ones (`? UNKNOWN ... FFFF`), reads failed (49-65 lost edges per
             * read batch). The ADC runs free on PA1, so each pass adds the latest sample to a 4-sample
             * mean and keeps the highest mean: a one-sample spike counts a quarter (the plain highest
             * sample caught spikes on the FM-5XX - 781 against a ~400 carrier). Not within 2 ms of
             * our own reply: the AGC is still recovering then. Measuring only in gaps between frames
             * instead found almost none on the LJYZN-105 (Selects 249 us apart, Query 90 us after). */
            if (cal && (int32_t)(TIM2->CNT - g_txend) > (int32_t)(2000u * CYC_US)){
                g_pk4[g_pk4i++ & 3u] = (uint16_t)ADC1->DR;
                uint16_t m = (uint16_t)((g_pk4[0] + g_pk4[1] + g_pk4[2] + g_pk4[3]) / 4u);
                if (m > g_rx_pk) g_rx_pk = m;
            }
            if (idle > 300u * CYC_US){                      /* longer than any in-frame interval */
                if (rx_n >= 3){ frame_done(rx_n); rx_n = 0; }        /* frame ended with no follow-up yet */
                if (g_have_link && !g_prep_ok) prep_reply();
                if (g_have_link && g_epc_dirty) prep_epc();
                /* Raise a threshold that is too low for the carrier now there (see the peak tracking
                 * further up): below 33 % of it, it goes to 40 %. 25 % (the bottom of thr_fits()'s
                 * window) was not enough - the LJYZN-105's shallow PIE dips were still lost with the
                 * threshold at 25-33 %. Only raised, never lowered, and only here between frames. */
                if (cal && g_rx_pk > base + g_floor){
                    uint32_t c = (uint32_t)(g_rx_pk - base), t = (g_thr > base) ? (uint32_t)(g_thr - base) : 0u;
                    if (t * 100u < c * 33u){
                        uint16_t want = (uint16_t)(base + (c * 2u) / 5u), was = g_thr;
                        dac3_set(want); g_thr = want; g_thr_pk = g_rx_pk; g_ncal_raise++;
                        ev_lvl_begin(1); log_s("CAL raised thr="); log_u(want); log_s(" (was "); log_u(was);
                        log_s(", carrier "); log_u(g_rx_pk); log_s(")\r\n");
                    }
                }
            }
            /* Log lines and console commands only after a longer quiet spell: they can take tens of
             * us, and the FM-5XX sends its Query 312 us after a Select - work started at 300 us ran
             * into that Query and lost its first edges (hidden until the Select decode got fast:
             * the slow one used up those 12 us). 600 us still fits between its QueryReps (836 us). */
            if (idle > 600u * CYC_US){
                sniff_service();
                deferred_log_one();
                console_poll();                             /* console: only while the air is quiet */
            }
            /* Comparator low for 3 ms with no edges = carrier off, i.e. the tag lost power.
             * Not shorter: this reader pauses ~1 ms between its Selects and the Query, and a
             * reset there would wipe the flags the Select just set. Its real carrier-off gap
             * between rounds is 5-6.5 ms. */
            if (!rx_por_done && idle > g_por_us * CYC_US && !(COMP1->CSR & COMP_CSR_VALUE)){
                if (g_verbose >= 2u && g_state >= ST_OPEN){             /* losing an access session */
                    ev_lvl_begin(2); log_s("CARRIER LOST in state "); log_u(g_state); log_s(" -> power reset\r\n");
                }
                tag_power_reset(); g_npor++; rx_por_done = 1; g_rx_pk = 0;
            }
            /* Carrier gone for a second: re-measure its level next time it appears. Not sooner -
             * the measurement takes ~30 ms, and after shorter pauses that blind spot swallowed
             * the Selects the reader sends as soon as its carrier is back. */
            /* Carrier off for 100 ms (longer than the gaps inside an inventory): store changes. */
            if (idle > 20000u * CYC_US) co_flush();
            if (g_nv_dirty && idle > 100000u * CYC_US && !(COMP1->CSR & COMP_CSR_VALUE)) nv_save();
            if (g_b6_dirty && idle > 100000u * CYC_US && !(COMP1->CSR & COMP_CSR_VALUE)) b6nv_save();
            if (g_fl_on && idle > 100000u * CYC_US && !(COMP1->CSR & COMP_CSR_VALUE)) fl_flush();
            if (cal && idle > 1000000u * CYC_US){ log_stats(); cal = 0; }
        }
    }
}
