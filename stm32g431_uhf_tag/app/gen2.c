#include "gen2.h"

/* ---------- CRC-16 (CCITT, poly 0x1021, preset 0xFFFF, MSB-first) ----------
 * Tag transmits the ONES-COMPLEMENT of this register after PC+EPC.
 * Reader recomputes over PC+EPC+CRC and checks the residue == 0x1D0F. */
uint16_t gen2_crc16(const uint8_t *d, size_t n){
    uint16_t crc = 0xFFFF;
    for (size_t i=0;i<n;i++){
        crc ^= (uint16_t)d[i] << 8;
        for (int b=0;b<8;b++) crc = (crc & 0x8000) ? (uint16_t)((crc<<1)^0x1021) : (uint16_t)(crc<<1);
    }
    return crc;
}

/* PRNG for RN16. NOTE: the spec's RNG has defined statistical properties;
 * a xorshift is fine for emulation. Swap for the HW RNG if your part has one. */
uint16_t gen2_rn16(gen2_tag_t *t){
    uint32_t x = t->rng ? t->rng : 0xACE1u;
    x ^= x<<13; x ^= x>>17; x ^= x<<5; t->rng = x;
    return (uint16_t)(x & 0xFFFF);
}

/* ---------- bit helpers (one byte per bit, MSB-first as on the air) ---------- */
static uint32_t rd(const uint8_t *b, size_t s, size_t len){
    uint32_t v=0; for(size_t i=0;i<len;i++) v=(v<<1)|(b[s+i]&1); return v;
}
static void put_u16(uint8_t *b, size_t *n, uint16_t v){ for(int i=15;i>=0;i--) b[(*n)++]=(v>>i)&1; }
static void put_u8 (uint8_t *b, size_t *n, uint8_t  v){ for(int i=7 ;i>=0;i--) b[(*n)++]=(v>>i)&1; }

/* ---------- PIE downlink: classify symbol durations into bits ----------
 * Each duration = falling-edge to falling-edge (one data symbol).
 * data-0 ~= Tari, data-1 ~= 1.5..2*Tari, RTcal = data0+data1, pivot = RTcal/2. */
size_t gen2_pie_classify(const uint32_t *dur, size_t n, uint32_t rtcal, uint8_t *out){
    uint32_t pivot = rtcal/2;
    for (size_t i=0;i<n;i++) out[i] = (dur[i] > pivot) ? 1u : 0u;
    return n;
}

/* ---------- command parser ---------- */
void gen2_parse_cmd(const uint8_t *b, size_t nb, gen2_cmd_t *o){
    *o = (gen2_cmd_t){0}; o->type = CMD_UNKNOWN;
    if (nb < 2) return;
    if (rd(b,0,2)==0x0){ o->type=CMD_QUERYREP; o->qa_session=(uint8_t)rd(b,2,2); return; }   /* 00 */
    if (rd(b,0,2)==0x1){ if(nb>=18){o->type=CMD_ACK; o->rn16=(uint16_t)rd(b,2,16);} return; } /* 01 + RN16 */
    if (nb < 4) return;
    uint32_t c4 = rd(b,0,4);
    if (c4==0x8){ /* 1000 Query */
        o->type=CMD_QUERY;
        o->dr=(uint8_t)rd(b,4,1); o->m=(uint8_t)rd(b,5,2); o->trext=(uint8_t)rd(b,7,1);
        o->sel=(uint8_t)rd(b,8,2); o->session=(uint8_t)rd(b,10,2); o->target=(uint8_t)rd(b,12,1);
        o->q=(uint8_t)rd(b,13,4); /* bits 17..21 = CRC-5 (verify optional) */
        return;
    }
    if (c4==0x9){ o->type=CMD_QUERYADJ; o->qa_session=(uint8_t)rd(b,4,2); o->updn=(uint8_t)rd(b,6,3); return; }
    if (c4==0xA){ o->type=CMD_SELECT; return; }
    if (nb>=8 && rd(b,0,8)==0xC0){ o->type=CMD_NAK; return; } /* 11000000 */
}

/* ---------- FM0 (biphase-space) encoder -> half-symbol levels ----------
 * Rule: invert at every symbol boundary; data-0 adds a mid-symbol transition.
 * Prepends preamble (+ pilot tone if trext) and appends the required dummy-1.
 * VERIFY the preamble violation / pilot length against your reader on the bench. */
/* Output byte for level 0 / 1 (gen2_encode_to lets the caller write its own symbols directly). */
static uint8_t g_map[2] = { 0, 1 };
static uint8_t fm0_bit(uint8_t bit, uint8_t cur, uint8_t *lv, size_t *k){
    uint8_t h1 = !cur;                 /* boundary transition */
    uint8_t h2 = bit ? h1 : (uint8_t)!h1;  /* '1' = no mid transition, '0' = mid transition */
    lv[(*k)++]=g_map[h1]; lv[(*k)++]=g_map[h2]; return h2;
}
size_t gen2_fm0_encode(const uint8_t *bits, size_t nbits, uint8_t trext, uint8_t *lv, size_t cap){
    size_t k=0; uint8_t cur=0;
    (void)cap;
    if (trext){ for(int i=0;i<12;i++) cur=fm0_bit(0,cur,lv,&k); } /* pilot tone: 12 leading zeros */
    /* FM0 preamble "1010 v 1" (TRext=0 form): 1,0,1,0 then a phase-violation, then 1 */
    cur=fm0_bit(1,cur,lv,&k); cur=fm0_bit(0,cur,lv,&k);
    cur=fm0_bit(1,cur,lv,&k); cur=fm0_bit(0,cur,lv,&k);
    { uint8_t h1=cur, h2=cur; lv[k++]=g_map[h1]; lv[k++]=g_map[h2]; cur=h2; }    /* violation: NO boundary transition */
    cur=fm0_bit(1,cur,lv,&k);
    for (size_t i=0;i<nbits;i++) cur=fm0_bit(bits[i],cur,lv,&k);   /* payload */
    cur=fm0_bit(1,cur,lv,&k);                                      /* dummy-1 terminator */
    return k;
}

/* ---------- reply payload builders ---------- */
size_t gen2_build_rn16_bits(uint16_t rn16, uint8_t *b, size_t cap){
    (void)cap; size_t n=0; put_u16(b,&n,rn16); return n;
}
size_t gen2_build_epc_reply(const gen2_tag_cfg_t *cfg, uint8_t *b, size_t cap){
    (void)cap;
    uint8_t buf[2+GEN2_EPC_MAX_BYTES];
    buf[0]=cfg->pc>>8; buf[1]=cfg->pc&0xFF;
    for (uint8_t i=0;i<cfg->epc_len;i++) buf[2+i]=cfg->epc[i];
    uint16_t tx = (uint16_t)~gen2_crc16(buf, 2u+cfg->epc_len);  /* ones-complement on transmit */
    size_t n=0;
    put_u16(b,&n,cfg->pc);
    for (uint8_t i=0;i<cfg->epc_len;i++) put_u8(b,&n,cfg->epc[i]);
    put_u16(b,&n,tx);
    return n;
}

/* ---------- inventory state machine ---------- */
gen2_tx_kind_t gen2_step(gen2_tag_t *t, const gen2_cmd_t *c, const gen2_tag_cfg_t *cfg,
                         uint8_t *txb, size_t *txn, size_t cap){
    switch (c->type){
    case CMD_QUERY:
        t->q = c->q;
        t->slot = (uint16_t)(gen2_rn16(t) & ((1u<<c->q)-1u));   /* random slot in [0,2^Q) */
        if (t->slot==0){ t->rn16=gen2_rn16(t); t->state=TAG_REPLY; *txn=gen2_build_rn16_bits(t->rn16,txb,cap); return TX_RN16; }
        t->state=TAG_READY; return TX_NONE;
    case CMD_QUERYREP:
        if (t->state!=TAG_ACKED && t->slot>0){ if(--t->slot==0){ t->rn16=gen2_rn16(t); t->state=TAG_REPLY; *txn=gen2_build_rn16_bits(t->rn16,txb,cap); return TX_RN16; } }
        return TX_NONE;
    case CMD_ACK:
        if (t->state==TAG_REPLY && c->rn16==t->rn16){ t->state=TAG_ACKED; *txn=gen2_build_epc_reply(cfg,txb,cap); return TX_EPC; }
        t->state=TAG_READY; return TX_NONE;   /* RN16 mismatch -> drop, re-arbitrate */
    case CMD_NAK: t->state=TAG_READY; return TX_NONE;
    default: return TX_NONE;
    }
}

/* ---------- Miller-modulated subcarrier (M = 2 / 4 / 8) ----------
 * Stage 1: baseband Miller line code - phase inverts between two data-0s in
 *          sequence and in the middle of a data-1.
 * Stage 2: multiply by a square subcarrier of M cycles per bit.
 * Emits 2*M samples/bit, so the DMA tick rate stays 2*BLF (same as FM0).
 * The preamble (clean subcarrier lead + "010111") and lead-cycle counts are
 * spec-figure-derived - VERIFY against your reader on the bench. */
static uint8_t miller_bit(uint8_t b, uint8_t *prev, uint8_t *s, int cyc, uint8_t *lv, size_t *k){
    if (b==0 && *prev==0) *s = (uint8_t)!*s;            /* inversion between two data-0s */
    uint8_t h1 = *s, h2;
    if (b){ h2 = (uint8_t)!*s; *s = (uint8_t)!*s; }      /* data-1: mid-symbol inversion */
    else  { h2 = *s; }
    for (int j=0;j<2*cyc;j++){
        uint8_t sc = (uint8_t)(j & 1);                  /* square subcarrier */
        uint8_t bb = (j < cyc) ? h1 : h2;               /* baseband phase, flips at mid-bit */
        lv[(*k)++] = g_map[sc ^ bb];
    }
    *prev = b; return *s;
}
size_t gen2_miller_encode(const uint8_t *bits, size_t nbits, uint8_t m, uint8_t trext, uint8_t *lv, size_t cap){
    int cyc = (m==1)?2:(m==2)?4:(m==3)?8:0;
    if (cyc==0) return gen2_fm0_encode(bits,nbits,trext,lv,cap);   /* m==0 -> FM0 */
    (void)cap;
    size_t k=0; uint8_t s=0, prev=1;
    /* Lead-in is 4 (TRext=0) or 16 (TRext=1) SYMBOL periods of M/BLF each, i.e. 4*M or 16*M
     * subcarrier cycles - not a fixed 4/16 cycles. */
    int lead = (trext ? 16 : 4) * cyc;                  /* leading subcarrier cycles */
    for (int c=0;c<lead*2;c++) lv[k++] = g_map[c & 1];
    static const uint8_t pre[6] = {0,1,0,1,1,1};        /* Miller preamble "010111" (VERIFY) */
    for (int i=0;i<6;i++) miller_bit(pre[i], &prev, &s, cyc, lv, &k);
    for (size_t i=0;i<nbits;i++) miller_bit(bits[i], &prev, &s, cyc, lv, &k);
    miller_bit(1, &prev, &s, cyc, lv, &k);              /* dummy-1 terminator */
    return k;
}
size_t gen2_encode(const uint8_t *bits, size_t nbits, uint8_t m, uint8_t trext, uint8_t *lv, size_t cap){
    return (m==0) ? gen2_fm0_encode(bits,nbits,trext,lv,cap)
                  : gen2_miller_encode(bits,nbits,m,trext,lv,cap);
}
/* As gen2_encode, but writes `lv0` / `lv1` for level 0 / 1 - e.g. the bytes a DMA stream drives
 * onto a pin - so no intermediate level buffer is needed. Bytes are written strictly in order. */
size_t gen2_encode_to(const uint8_t *bits, size_t nbits, uint8_t m, uint8_t trext, uint8_t *out, size_t cap,
                      uint8_t lv0, uint8_t lv1){
    g_map[0] = lv0; g_map[1] = lv1;
    size_t n = gen2_encode(bits, nbits, m, trext, out, cap);
    g_map[0] = 0; g_map[1] = 1;
    return n;
}

/* ================= DECODE side (monitor / second board) ================= */

/* FM0 from transition intervals (edge timing). iv[i] = ticks between successive
 * transitions of the demodulated backscatter; bit_ticks = one bit period in the
 * same units (learned from the preamble). long interval -> '1'; a pair of
 * half-length intervals -> '0'. Start with the decoder synced to the data (the
 * preamble sets bit_ticks and the data start). */
size_t gen2_fm0_decode_intervals(const uint32_t *iv, size_t n, uint32_t bit_ticks, uint8_t *bits, size_t cap){
    uint32_t pivot = (bit_ticks*3u)/4u;          /* between 0.5T and 1.0T */
    size_t nb=0; int pending=0;
    for (size_t i=0;i<n && nb<cap;i++){
        if (iv[i] > pivot){ bits[nb++]=1; pending=0; }
        else { if (pending){ bits[nb++]=0; pending=0; } else pending=1; }
    }
    return nb;
}

/* Miller from a level stream sampled at 2*BLF (2*M samples/bit), payload aligned
 * to an even global sample index (true after the standard preamble). Recovers
 * baseband = level XOR subcarrier, bit = (mid-bit phase flip present). */
size_t gen2_miller_decode(const uint8_t *lv, size_t n, uint8_t m, uint8_t *bits, size_t cap){
    int cyc = (m==1)?2:(m==2)?4:(m==3)?8:0; if(!cyc) return 0;
    size_t spb=(size_t)2*cyc, nb=0;
    for (size_t b=0; (b+1)*spb<=n && nb<cap; b++){
        uint8_t h1 = lv[b*spb]       ^ (uint8_t)((b*spb)       & 1u);
        uint8_t h2 = lv[b*spb + cyc] ^ (uint8_t)((b*spb + cyc) & 1u);
        bits[nb++] = (h1!=h2) ? 1u : 0u;
    }
    return nb;
}

/* Scan a decoded bit stream for a PC+EPC+CRC reply, using the CRC-16 residue
 * (0x1D0F) as the alignment oracle - so it self-validates without needing exact
 * preamble framing. Returns 1 and fills bytes/nby on the first valid window. */
int gen2_find_reply(const uint8_t *bits, size_t nb, uint8_t *bytes, size_t *nby){
    for (size_t off=0; off+32<=nb; off++){
        for (size_t words=1; words<=15; words++){          /* EPC words: reply=(1+words+1)*16 bits */
            size_t total=(1u+words+1u)*16u;
            if (off+total>nb) break;
            uint8_t tmp[34]; size_t k=0;
            for (size_t i=0;i<total;i+=8){ uint8_t b=0; for(int j=0;j<8;j++) b=(uint8_t)((b<<1)|bits[off+i+j]); tmp[k++]=b; }
            if (gen2_crc16(tmp,k)==0x1D0F){ for(size_t i=0;i<k;i++) bytes[i]=tmp[i]; *nby=k; return 1; }
        }
    }
    return 0;
}
