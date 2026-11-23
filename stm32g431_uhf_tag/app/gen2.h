/* gen2.h - EPC Gen2 (ISO 18000-63) tag-emulator core, portable C.
 * Data-emulation subset: inventory round only (Query/QueryRep/QueryAdjust/ACK).
 * Hardware-independent: unit-tested on host, then linked into the STM32 glue. */
#ifndef GEN2_H
#define GEN2_H
#include <stdint.h>
#include <stddef.h>

#define GEN2_EPC_MAX_BYTES 62      /* 496 bits, the longest EPC a PC word can describe (31 words) */

typedef struct {            /* the "data" we present */
    uint16_t pc;            /* Protocol-Control word (length field must match epc_len) */
    uint8_t  epc[GEN2_EPC_MAX_BYTES];
    uint8_t  epc_len;       /* bytes */
} gen2_tag_cfg_t;

typedef enum { CMD_UNKNOWN=0, CMD_QUERY, CMD_QUERYADJ, CMD_QUERYREP, CMD_ACK, CMD_NAK, CMD_SELECT } gen2_cmd_type_t;

typedef struct {
    gen2_cmd_type_t type;
    uint8_t dr, m, trext, sel, session, target, q;  /* Query */
    uint16_t rn16;                                   /* ACK */
    uint8_t qa_session, updn;                        /* QueryRep / QueryAdjust */
} gen2_cmd_t;

typedef enum { TAG_READY, TAG_REPLY, TAG_ACKED } gen2_state_t;
typedef struct { gen2_state_t state; uint16_t slot, rn16; uint8_t q; uint32_t rng; } gen2_tag_t;
typedef enum { TX_NONE, TX_RN16, TX_EPC } gen2_tx_kind_t;

uint16_t gen2_crc16(const uint8_t *d, size_t n);   /* poly 0x1021, init 0xFFFF, MSB-first */
uint16_t gen2_rn16(gen2_tag_t *t);

size_t gen2_pie_classify(const uint32_t *dur, size_t n, uint32_t rtcal_ticks, uint8_t *bits_out);
void   gen2_parse_cmd(const uint8_t *bits, size_t nbits, gen2_cmd_t *out);

size_t gen2_fm0_encode(const uint8_t *bits, size_t nbits, uint8_t trext, uint8_t *levels, size_t cap);
size_t gen2_build_epc_reply(const gen2_tag_cfg_t *cfg, uint8_t *bits, size_t cap);
size_t gen2_build_rn16_bits(uint16_t rn16, uint8_t *bits, size_t cap);
size_t gen2_miller_encode(const uint8_t *bits, size_t nbits, uint8_t m, uint8_t trext, uint8_t *levels, size_t cap);
size_t gen2_encode(const uint8_t *bits, size_t nbits, uint8_t m, uint8_t trext, uint8_t *levels, size_t cap);
size_t gen2_encode_to(const uint8_t *bits, size_t nbits, uint8_t m, uint8_t trext, uint8_t *out, size_t cap,
                      uint8_t lv0, uint8_t lv1);
size_t gen2_fm0_decode_intervals(const uint32_t *iv, size_t n, uint32_t bit_ticks, uint8_t *bits, size_t cap);
size_t gen2_miller_decode(const uint8_t *levels, size_t n, uint8_t m, uint8_t *bits, size_t cap);
int    gen2_find_reply(const uint8_t *bits, size_t nb, uint8_t *bytes, size_t *nby);

gen2_tx_kind_t gen2_step(gen2_tag_t *t, const gen2_cmd_t *cmd, const gen2_tag_cfg_t *cfg,
                         uint8_t *txbits, size_t *txnbits, size_t cap);
#endif
