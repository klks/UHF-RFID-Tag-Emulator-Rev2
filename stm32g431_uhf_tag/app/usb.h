/* usb.h - USB CDC-ACM virtual COM port on the G431's USB FS device (PA11 DM / PA12 DP).
 * Polled from the main loop, never from an interrupt, so it cannot delay edge capture or a reply. */
#ifndef USB_H
#define USB_H
#include <stdint.h>

void     usb_init(void);              /* HSI48 + CRS, USB peripheral, D+ pull-up */
void     usb_poll(uint32_t max_events);  /* handle up to max_events bus events (each ~1-2 us) */
uint8_t  usb_configured(void);        /* a host has set a configuration (enumeration done) */
void     usb_pullup(uint8_t on);      /* D+ pull-up on / off: off = unplugged as far as the host can tell */
uint8_t  usb_live(void);              /* configured, host has the port open (DTR) and is reading */
uint32_t usb_tx_room(void);           /* bytes usb_tx() takes now: 0, or 63 */
void     usb_tx(const uint8_t *p, uint32_t n);
int      usb_getc(void);              /* -1 if nothing waiting */
#endif
