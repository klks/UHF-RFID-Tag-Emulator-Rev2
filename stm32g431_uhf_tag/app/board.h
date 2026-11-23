/* board.h - STM32G431CBT6 core board support for the UHF tag front end (bare-metal CMSIS).
 *   PA1  DET_IN : ADC1_IN2 (diagnostics) and COMP1_INP (edge capture)
 *   PA8  MOD    : HIGH = switch open (RX / idle), LOW = antenna node shorted
 *   PA9  USART1 TX, PA10 USART1 RX   (115200 8N1)
 *   PA0  the core board's K1 button to GND: do not drive it (COMP1_OUT is not routed out)
 */
#ifndef BOARD_H
#define BOARD_H
#include "stm32g4xx.h"
#include <stdint.h>

/* Which carrier board the image is built for: build.sh <app> [flash] [rev1|rev2] sets BOARD_REV.
 *   rev1 = uhf_tag/ (wire header J3, reworked BAT854 detector, no amplifier)
 *   rev2 = uhf_tag_rev2/ (SMA input, biased BAT54S, TLV9061 x4.9, AGC, W25Q64 log flash on SPI1)
 * Both boards use PA1 DET_IN, PA8 MOD (same polarity), PA9/PA10. Everything that differs goes
 * here, not into tag.c. The values marked "as rev1" are the rev2 starting points,
 * to be re-tuned on the bench. */
#ifndef BOARD_REV
#define BOARD_REV 2
#endif
#if BOARD_REV == 1
#define BOARD_NAME        "rev1"
#define BOARD_FLOOR       200u     /* carrier gate, ADC counts above the boot baseline */
#define BOARD_SPI_FLASH   0        /* no SPI flash on the board (no event log, no USB update slots) */
#elif BOARD_REV == 2
#define BOARD_NAME        "rev2"
#define BOARD_FLOOR       50u      /* bench 2026-11-20: carriers of 110-175 counts at 20 dBm on the
                                    * ES-F3105U and YRM100 failed at 200 and pass at 100; at 50 the
                                    * ES-F3105U also passes at 14 dBm (carrier about 70). Idle peaks
                                    * are 5 counts or less */
#define BOARD_SPI_FLASH   1        /* W25Q64JV on SPI1: PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI. The firmware
                                    * finds the flash at boot either way; this only drives the
                                    * "image built for the other board" warning */
#else
#error "BOARD_REV must be 1 or 2"
#endif

#define MOD_PIN      8u
#define MOD_OPEN()   (GPIOA->BSRR = (1u << MOD_PIN))
#define MOD_SHORT()  (GPIOA->BRR  = (1u << MOD_PIN))

extern uint32_t board_sysclk_hz;      /* 170000000 */
extern uint8_t  board_hse_ok;         /* 1 = running from the 8 MHz crystal, 0 = HSI16 fallback */

/* One ADC conversion = (6.5 + 12.5) cycles of HCLK/4 = 19 / 42.5 MHz = 447.06 ns */
#define ADC_SAMPLE_NS 447u

void board_init(void);                /* clocks, GPIO, USART1, ADC1 free-running on PA1 */
void uart_putc(char c);
void uart_puts(const char *s);
void uart_putu(uint32_t v);
void uart_puthex(uint32_t v, int digits);
int  uart_getc_nb(void);              /* -1 if nothing waiting */
/* JEDEC ID (0x9F) of an SPI flash on PA4-PA7, bit-banged once at boot, pins back to analog after.
 * W25Q64JV answers 0xEF4017; no flash (rev1: the pins are not connected) reads 0 because MISO
 * is pulled down meanwhile. Tells which board the image is actually running on. */
uint32_t board_flash_id(void);
/* Size from the JEDEC capacity byte (2^n bytes): W25Q64JV EF4017 = 8 MB, W25Q128JV EF4018 = 16 MB.
 * Both are fitted on rev2 boards (same pinout and commands; 128 Mbit still uses 3-byte addresses).
 * 0 = no flash or a code outside 64 kB .. 16 MB (larger parts need 4-byte addressing). */
static inline uint32_t board_flash_bytes(uint32_t id){
    uint32_t c = id & 0xFFu;
    return (id && c >= 0x10u && c <= 0x18u) ? (1u << c) : 0u;
}

/* SPI1 to the rev2 log flash (PA4 CS as GPIO, PA5 SCK / PA6 MISO / PA7 MOSI on AF5), mode 0,
 * 8-bit, 170 MHz / 8 = 21.25 MHz (the plain Read 03h allows 50 MHz). Polled, one byte at a time:
 * the log writer in tag.c sends a few bytes per main-loop pass, so nothing here may block long. */
void spi1_init(void);
/* Select: drop whatever an earlier transfer left in the RX FIFO, so each spi1_xfer() returns its own
 * byte. Deselect: only once the last byte has left the shifter (BSY clear) - raising CS one byte
 * early makes the chip ignore a Page Program or Erase (it must end on a byte boundary). */
static inline void spi1_cs(int low){
    if (low){ while (SPI1->SR & SPI_SR_RXNE) (void)*(volatile uint8_t *)&SPI1->DR; GPIOA->BRR = 1u << 4; }
    else { while (SPI1->SR & SPI_SR_BSY) { } GPIOA->BSRR = 1u << 4; }
}
static inline uint8_t spi1_xfer(uint8_t b){
    while (!(SPI1->SR & SPI_SR_TXE)) { }
    *(volatile uint8_t *)&SPI1->DR = b;
    while (!(SPI1->SR & SPI_SR_RXNE)) { }
    return *(volatile uint8_t *)&SPI1->DR;
}
static inline uint16_t adc_wait_sample(void){
    while (!(ADC1->ISR & ADC_ISR_EOC)) { }
    return (uint16_t)ADC1->DR;        /* reading DR clears EOC */
}
#endif
