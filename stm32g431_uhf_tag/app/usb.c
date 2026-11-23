/* usb.c - bare-metal USB CDC-ACM (virtual COM port) for the STM32G431 USB FS device.
 *
 * Polled only - no interrupts. The tag's receive path polls TIM2 input capture and its replies
 * are timed by a busy-wait, so an interrupt could make an edge or a reply late; instead the main
 * loop calls usb_poll() while the air is quiet. The host just sees NAKs in between, which USB
 * allows (bulk data waits; control transfers have a 500 ms / 5 s budget).
 *
 * Clock: HSI48 trimmed by the CRS to the host's 1 ms start-of-frame (crystal-less USB).
 * Endpoints: EP0 control 64, EP1 bulk OUT/IN 64 (data), EP2 interrupt IN 16 (CDC notifications,
 * never sent). Packet memory (1 KB, 16-bit access on the G4): BTABLE at 0, buffers from 0x40.
 * IN packets are at most 63 bytes, so every packet is short and Windows passes it on at once.
 */
#include "usb.h"
#include "board.h"

#define EPR(n)   (*(volatile uint16_t *)(USB_BASE + 4u * (n)))
#define PMA(off) (*(volatile uint16_t *)(USB_PMAADDR + (off)))
#define BT_TXADDR(n) PMA((n) * 8u + 0u)
#define BT_TXCNT(n)  PMA((n) * 8u + 2u)
#define BT_RXADDR(n) PMA((n) * 8u + 4u)
#define BT_RXCNT(n)  PMA((n) * 8u + 6u)
#define EP0_RXBUF 0x040u
#define EP0_TXBUF 0x080u
#define EP1_RXBUF 0x0C0u
#define EP1_TXBUF 0x100u
#define EP2_TXBUF 0x140u
#define RXCNT_64  (0x8000u | (1u << 10))    /* BL_SIZE = 32-byte blocks, NUM_BLOCK = 2 - 1 */
#define CTR_BOTH  (USB_EP_CTR_RX | USB_EP_CTR_TX)  /* writing 1 to a CTR bit leaves it alone */

/* ---------------- descriptors ---------------- */
static const uint8_t dev_desc[18] = {
    18, 1, 0x00, 0x02, 0x02, 0x00, 0x00, 64,    /* USB 2.0, class CDC, EP0 64 bytes */
    0x83, 0x04, 0x40, 0x57, 0x00, 0x01,         /* VID 0483 PID 5740 (ST virtual COM port), rev 1.00 */
    1, 2, 3, 1                                  /* strings: manufacturer, product, serial; 1 config */
};
static const uint8_t cfg_desc[67] = {
    9, 2, 67, 0, 2, 1, 0, 0x80, 50,             /* 2 interfaces, bus powered, 100 mA */
    9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,         /* interface 0: communications, ACM, AT commands */
    5, 0x24, 0x00, 0x10, 0x01,                  /* header, CDC 1.10 */
    5, 0x24, 0x01, 0x00, 0x01,                  /* call management: data on interface 1 */
    4, 0x24, 0x02, 0x02,                        /* ACM: line coding + control line state */
    5, 0x24, 0x06, 0, 1,                        /* union: master 0, slave 1 */
    7, 5, 0x82, 0x03, 16, 0, 16,                /* EP2 IN interrupt, 16 bytes, 16 ms */
    9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0,         /* interface 1: data */
    7, 5, 0x01, 0x02, 64, 0, 0,                 /* EP1 OUT bulk 64 */
    7, 5, 0x81, 0x02, 64, 0, 0                  /* EP1 IN bulk 64 */
};
static const uint8_t str_lang[4] = { 4, 3, 0x09, 0x04 };
static uint8_t str_buf[2 + 2 * 32];             /* string descriptors are built here on request */

static uint32_t str_make(const char *s){
    uint32_t n = 0;
    while (s[n] && n < 32u){ str_buf[2 + 2 * n] = (uint8_t)s[n]; str_buf[3 + 2 * n] = 0; n++; }
    str_buf[0] = (uint8_t)(2 + 2 * n); str_buf[1] = 3;
    return str_buf[0];
}
static uint32_t str_serial(void){                   /* the chip's 96-bit unique ID, in hex */
    char s[25]; const uint32_t *uid = (const uint32_t *)UID_BASE;
    for (int w = 0; w < 3; w++)
        for (int i = 0; i < 8; i++) s[w * 8 + i] = "0123456789ABCDEF"[(uid[w] >> (28 - 4 * i)) & 0xF];
    s[24] = 0;
    return str_make(s);
}

/* ---------------- state ---------------- */
static uint8_t  u_cfg = 0, u_dtr = 0, u_susp = 0;
static uint8_t  u_addr = 0;                     /* SET_ADDRESS: applied once its status stage is done */
static uint8_t  u_out = 0;                      /* 1: the next EP0 OUT packet is SET_LINE_CODING data */
static const uint8_t *c_ptr; static uint16_t c_left; static uint8_t c_zlp, c_sending;
static uint8_t  u_line[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };   /* 115200 8N1 (not used) */
static uint8_t  tx_busy = 0, tx_stale = 0;
static uint32_t tx_t0 = 0;
#define URX 256u
static uint8_t  u_rx[URX];
static uint32_t u_rh = 0, u_rt = 0;
static uint8_t  u_rx_nak = 0;                   /* EP1 OUT left NAKing: no room for another packet */

/* ---------------- endpoint register helpers (toggle bits flip when written with 1) ---------------- */
static void ep_stat_tx(uint32_t n, uint16_t stat){
    uint16_t r = EPR(n);
    EPR(n) = (uint16_t)(((r & USB_EPTX_DTOGMASK) ^ stat) | CTR_BOTH);
}
static void ep_stat_rx(uint32_t n, uint16_t stat){
    uint16_t r = EPR(n);
    EPR(n) = (uint16_t)(((r & USB_EPRX_DTOGMASK) ^ stat) | CTR_BOTH);
}
static void ep_clr_rx(uint32_t n){ EPR(n) = (uint16_t)((EPR(n) & USB_EPREG_MASK & ~USB_EP_CTR_RX) | USB_EP_CTR_TX); }
static void ep_clr_tx(uint32_t n){ EPR(n) = (uint16_t)((EPR(n) & USB_EPREG_MASK & ~USB_EP_CTR_TX) | USB_EP_CTR_RX); }
/* Type + address, data toggles to 0, given RX / TX status. */
static void ep_open(uint32_t n, uint16_t type_addr, uint16_t rx, uint16_t tx){
    uint16_t r = EPR(n);
    uint16_t tog = (uint16_t)((r & (USB_EP_DTOG_RX | USB_EPRX_STAT | USB_EP_DTOG_TX | USB_EPTX_STAT)) ^ (rx | tx));
    EPR(n) = (uint16_t)(type_addr | tog | CTR_BOTH);
}
static void pma_wr(uint32_t off, const uint8_t *p, uint32_t n){
    volatile uint16_t *d = &PMA(off);
    for (uint32_t i = 0; i < n; i += 2){
        uint16_t v = p[i];
        if (i + 1u < n) v |= (uint16_t)(p[i + 1u] << 8);
        *d++ = v;
    }
}
static void pma_rd(uint32_t off, uint8_t *p, uint32_t n){
    volatile const uint16_t *s = &PMA(off);
    for (uint32_t i = 0; i < n; i += 2){
        uint16_t v = *s++;
        p[i] = (uint8_t)v;
        if (i + 1u < n) p[i + 1u] = (uint8_t)(v >> 8);
    }
}

/* ---------------- EP0 control transfers ---------------- */
static void ep0_chunk(void){
    uint16_t n = c_left > 64u ? 64u : c_left;
    if (!n) c_zlp = 0;
    pma_wr(EP0_TXBUF, c_ptr, n);
    BT_TXCNT(0) = n;
    c_ptr += n; c_left = (uint16_t)(c_left - n);
    ep_stat_tx(0, USB_EP_TX_VALID);
}
static void ep0_in(const uint8_t *p, uint32_t len, uint16_t wlen){
    if (len > wlen) len = wlen;
    c_ptr = p; c_left = (uint16_t)len;
    c_zlp = (len < wlen && (len % 64u) == 0u);   /* a full last packet needs a zero-length one after */
    c_sending = 1;
    ep0_chunk();
}
static void ep0_status_in(void){ c_sending = 0; BT_TXCNT(0) = 0; ep_stat_tx(0, USB_EP_TX_VALID); }
static void ep0_stall(void){ c_sending = 0; ep_stat_tx(0, USB_EP_TX_STALL); }

static void ep1_open(void){
    BT_TXADDR(1) = EP1_TXBUF; BT_TXCNT(1) = 0; BT_RXADDR(1) = EP1_RXBUF; BT_RXCNT(1) = RXCNT_64;
    ep_open(1, (uint16_t)(USB_EP_BULK | 1u), USB_EP_RX_VALID, USB_EP_TX_NAK);
    tx_busy = 0; tx_stale = 0; u_rx_nak = 0;
}
static void ep2_open(void){
    BT_TXADDR(2) = EP2_TXBUF; BT_TXCNT(2) = 0; BT_RXADDR(2) = 0; BT_RXCNT(2) = 0;
    ep_open(2, (uint16_t)(USB_EP_INTERRUPT | 2u), USB_EP_RX_DIS, USB_EP_TX_NAK);
}

static void on_setup(const uint8_t *s){
    uint8_t rt = s[0], rq = s[1];
    uint16_t val = (uint16_t)(s[2] | (s[3] << 8)), idx = (uint16_t)(s[4] | (s[5] << 8));
    uint16_t len = (uint16_t)(s[6] | (s[7] << 8));
    static const uint8_t zero2[2] = { 0, 0 };
    u_out = 0; c_sending = 0; c_left = 0;
    if ((rt & 0x60u) == 0x00u){                 /* standard */
        switch (rq){
        case 6: {                               /* GET_DESCRIPTOR */
            uint8_t type = (uint8_t)(val >> 8), i = (uint8_t)val;
            if (type == 1) ep0_in(dev_desc, sizeof dev_desc, len);
            else if (type == 2) ep0_in(cfg_desc, sizeof cfg_desc, len);
            else if (type == 3 && i == 0) ep0_in(str_lang, sizeof str_lang, len);
            else if (type == 3 && i == 1) ep0_in(str_buf, str_make("UHF tag emulator"), len);
            else if (type == 3 && i == 2) ep0_in(str_buf, str_make("UHF tag console"), len);
            else if (type == 3 && i == 3) ep0_in(str_buf, str_serial(), len);
            else ep0_stall();                   /* device qualifier etc.: full-speed only */
            return;
        }
        case 5: u_addr = (uint8_t)(val & 0x7Fu); ep0_status_in(); return;     /* SET_ADDRESS */
        case 9:                                                               /* SET_CONFIGURATION */
            u_cfg = (uint8_t)val; u_dtr = 0;
            if (u_cfg){ ep1_open(); ep2_open(); u_rh = u_rt = 0; }
            ep0_status_in(); return;
        case 8: ep0_in(&u_cfg, 1, len); return;                               /* GET_CONFIGURATION */
        case 0: ep0_in(zero2, 2, len); return;                                /* GET_STATUS */
        case 10: ep0_in(zero2, 1, len); return;                               /* GET_INTERFACE */
        case 11: ep0_status_in(); return;                                     /* SET_INTERFACE */
        case 1: case 3:                                                       /* CLEAR / SET_FEATURE */
            if (rq == 1 && (rt & 0x1Fu) == 2u && val == 0){                   /* endpoint halt: reset toggles */
                if ((idx & 0x7Fu) == 1u) ep1_open();
                else if ((idx & 0x7Fu) == 2u) ep2_open();
            }
            ep0_status_in(); return;
        default: ep0_stall(); return;
        }
    }
    if ((rt & 0x60u) == 0x20u){                 /* CDC class */
        switch (rq){
        case 0x20: u_out = 1; return;           /* SET_LINE_CODING: 7 data bytes follow */
        case 0x21: ep0_in(u_line, sizeof u_line, len); return;
        case 0x22: u_dtr = (uint8_t)(val & 1u); ep0_status_in(); return;     /* SET_CONTROL_LINE_STATE */
        case 0x23: ep0_status_in(); return;     /* SEND_BREAK */
        default: ep0_stall(); return;
        }
    }
    ep0_stall();
}

/* A USB FS erratum ST lists for several STM32 families ("buffer description table update completes
 * after CTR interrupt triggers"; not checked against the G431 errata sheet): CTR_RX is set a little
 * before the packet memory - data and COUNTn_RX - has been written, so reading at once can return
 * the previous packet's count and bytes. ST's documented workaround is a short wait (~800 ns). Seen here as 52 stale bytes of the previous packet spliced into a console line
 * (U w firmware uploads, about one in four 70 KB transfers, 2026-11-23). ~2 us at 170 MHz. */
static void pma_settle(void){ for (volatile uint32_t i = 0; i < 64u; i++) { } }
static void ep0_service(void){
    uint16_t r = EPR(0);
    if (r & USB_EP_CTR_TX){
        ep_clr_tx(0);
        if (u_addr){ USB->DADDR = (uint16_t)(USB_DADDR_EF | u_addr); u_addr = 0; }
        if (c_sending){ if (c_left || c_zlp) ep0_chunk(); else c_sending = 0; }
    }
    if (r & USB_EP_CTR_RX){
        pma_settle();
        uint32_t n = BT_RXCNT(0) & 0x3FFu;
        if (r & USB_EP_SETUP){
            uint8_t s[8];
            pma_rd(EP0_RXBUF, s, 8);
            ep_clr_rx(0);
            on_setup(s);
        } else {
            if (u_out == 1u && n >= 7u){ pma_rd(EP0_RXBUF, u_line, 7); u_out = 0; ep_clr_rx(0); ep0_status_in(); }
            else ep_clr_rx(0);                  /* status stage of an IN transfer */
        }
        ep_stat_rx(0, USB_EP_RX_VALID);
    }
}
static uint32_t rx_room(void){ return URX - 1u - ((u_rh - u_rt) & (URX - 1u)); }
static void ep1_service(void){
    uint16_t r = EPR(1);
    if (r & USB_EP_CTR_TX){ ep_clr_tx(1); tx_busy = 0; tx_stale = 0; }
    if (r & USB_EP_CTR_RX){
        pma_settle();
        uint32_t n = BT_RXCNT(1) & 0x3FFu;
        uint8_t b[64];
        if (n > 64u) n = 64u;
        pma_rd(EP1_RXBUF, b, n);
        ep_clr_rx(1);
        for (uint32_t i = 0; i < n; i++){ u_rx[u_rh] = b[i]; u_rh = (u_rh + 1u) & (URX - 1u); }
        if (rx_room() >= 64u) ep_stat_rx(1, USB_EP_RX_VALID);
        else u_rx_nak = 1;
    }
}

static void on_reset(void){
    USB->BTABLE = 0;
    BT_TXADDR(0) = EP0_TXBUF; BT_TXCNT(0) = 0; BT_RXADDR(0) = EP0_RXBUF; BT_RXCNT(0) = RXCNT_64;
    ep_open(0, USB_EP_CONTROL, USB_EP_RX_VALID, USB_EP_TX_NAK);
    USB->DADDR = USB_DADDR_EF;
    u_cfg = 0; u_dtr = 0; u_addr = 0; u_out = 0; c_sending = 0; c_left = 0;
    tx_busy = 0; tx_stale = 0; u_rh = u_rt = 0; u_rx_nak = 0;
}

/* ---------------- public ---------------- */
void usb_init(void){
    RCC->CRRCR |= RCC_CRRCR_HSI48ON;
    for (uint32_t i = 0; i < 100000u && !(RCC->CRRCR & RCC_CRRCR_HSI48RDY); i++) { }
    RCC->APB1ENR1 |= RCC_APB1ENR1_USBEN | RCC_APB1ENR1_CRSEN;
    (void)RCC->APB1ENR1;
    RCC->CCIPR &= ~RCC_CCIPR_CLK48SEL;           /* 48 MHz from HSI48 (the reset value) */
    CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;   /* sync source: USB SOF (the reset value) */

    USB->CNTR = USB_CNTR_FRES;                   /* leave power-down, hold reset */
    for (volatile uint32_t i = 0; i < 2000u; i++) { }   /* t_STARTUP 1 us */
    USB->CNTR = 0;
    USB->ISTR = 0;
    on_reset();
    USB->BCDR |= USB_BCDR_DPPU;                  /* D+ pull-up: the host sees us now */
}

void usb_poll(uint32_t max_events){
    for (uint32_t k = 0; k < max_events; k++){
        uint16_t is = USB->ISTR;
        if (is & USB_ISTR_RESET){ USB->ISTR = (uint16_t)~USB_ISTR_RESET; on_reset(); u_susp = 0; continue; }
        if (is & USB_ISTR_CTR){
            uint32_t ep = is & USB_ISTR_EP_ID;
            if (ep == 0) ep0_service();
            else if (ep == 1) ep1_service();
            else { uint16_t r = EPR(ep); if (r & USB_EP_CTR_TX) ep_clr_tx(ep); if (r & USB_EP_CTR_RX) ep_clr_rx(ep); }
            continue;
        }
        uint16_t other = is & (USB_ISTR_SUSP | USB_ISTR_WKUP | USB_ISTR_SOF | USB_ISTR_ESOF |
                               USB_ISTR_ERR | USB_ISTR_PMAOVR | USB_ISTR_L1REQ);
        if (other){
            USB->ISTR = (uint16_t)~other;
            if (other & USB_ISTR_SUSP) u_susp = 1;
            if (other & (USB_ISTR_WKUP | USB_ISTR_SOF)) u_susp = 0;
        }
        break;
    }
    /* An IN packet the host has not collected for 50 ms: nobody is reading (a terminal that did
     * not drop DTR, or the cable is gone). Stop holding the log for it until it does. */
    if (tx_busy && !tx_stale && (TIM2->CNT - tx_t0) > 50000u * (170000000u / 1000000u)) tx_stale = 1;
}

uint8_t usb_configured(void){ return u_cfg != 0u; }
void usb_pullup(uint8_t on){ if (on) USB->BCDR |= USB_BCDR_DPPU; else USB->BCDR &= ~USB_BCDR_DPPU; }
uint8_t usb_live(void){ return u_cfg && u_dtr && !u_susp && !tx_stale; }

uint32_t usb_tx_room(void){ return (u_cfg && u_dtr && !u_susp && !tx_busy) ? 63u : 0u; }

void usb_tx(const uint8_t *p, uint32_t n){
    if (n > 63u) n = 63u;
    pma_wr(EP1_TXBUF, p, n);
    BT_TXCNT(1) = (uint16_t)n;
    ep_stat_tx(1, USB_EP_TX_VALID);
    tx_busy = 1; tx_t0 = TIM2->CNT;
}

int usb_getc(void){
    if (u_rt == u_rh) return -1;
    int c = u_rx[u_rt]; u_rt = (u_rt + 1u) & (URX - 1u);
    if (u_rx_nak && rx_room() >= 64u){ u_rx_nak = 0; ep_stat_rx(1, USB_EP_RX_VALID); }
    return c;
}
