/* boot.c - bootloader for the UHF tag firmware (STM32G431CB, pages 0-3 of the MCU flash).
 * Layout, records and states: app/fwimg.h. Runs from reset on HSI16 (no PLL, no interrupts).
 *
 *   1. A request left in TAMP->BKP0R by the firmware: FW_REQ_ROM starts the ST system bootloader
 *      (USB DFU) straight away, with the chip in its reset state; FW_REQ_PREV restores slot PREV.
 *   2. With an SPI flash (rev2), slot NEW's state decides:
 *        PEND   check it; copy the running firmware to PREV; INST; copy NEW in; TRIAL
 *        INST   (a reset cut the copy short) copy NEW in again; TRIAL
 *        TRIAL  boot it again, up to FW_TRIES times, under the watchdog; then roll back to PREV
 *   3. Start the firmware if its fw_info_t record and CRC are good. If not, reinstall it from
 *      NEW or PREV; failing that, start the ST system bootloader so USB DFU can still recover it.
 * Without an SPI flash (rev1) only steps 1 and 3 apply.
 * No .data (the startup copies nothing): only locals, constants and zeroed .bss. */
#include "stm32g4xx.h"
#include "fwimg.h"

extern uint32_t _estack, _sbss, _ebss;
void Reset_Handler(void);
static void fault(void){ NVIC_SystemReset(); }
__attribute__((section(".isr_vector"), used))
static void (*const vectors[16])(void) = {
    (void (*)(void))&_estack, Reset_Handler, fault, fault, fault, fault, fault, 0, 0, 0, 0, fault, fault, 0, fault, fault
};

static void delay(volatile uint32_t n){ while (n--) { } }

/* ---------------- SPI flash on SPI1: PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI ---------------- */
static void sf_init(void){
    const uint32_t m = (3u << 8) | (3u << 10) | (3u << 12) | (3u << 14);
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN; (void)RCC->APB2ENR;
    GPIOA->BSRR = 1u << 4;                                            /* CS high first */
    GPIOA->PUPDR = (GPIOA->PUPDR & ~m) | (2u << 12);                  /* MISO pull-down: no chip reads 0 */
    GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~m) | (1u << 8) | (1u << 10) | (1u << 12) | (1u << 14);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFFFu << 20)) | (5u << 20) | (5u << 24) | (5u << 28);
    GPIOA->MODER = (GPIOA->MODER & ~m) | (1u << 8) | (2u << 10) | (2u << 12) | (2u << 14);
    SPI1->CR1 = 0;
    SPI1->CR2 = (7u << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI;            /* 16 MHz / 2, mode 0 */
    SPI1->CR1 |= SPI_CR1_SPE;
}
static void sf_cs(int low){
    if (low){ while (SPI1->SR & SPI_SR_RXNE) (void)*(volatile uint8_t *)&SPI1->DR; GPIOA->BRR = 1u << 4; }
    else { while (SPI1->SR & SPI_SR_BSY) { } GPIOA->BSRR = 1u << 4; }
}
static uint8_t sf_x(uint8_t b){
    while (!(SPI1->SR & SPI_SR_TXE)) { }
    *(volatile uint8_t *)&SPI1->DR = b;
    while (!(SPI1->SR & SPI_SR_RXNE)) { }
    return *(volatile uint8_t *)&SPI1->DR;
}
static void sf_cmd_a(uint8_t op, uint32_t a){ sf_x(op); sf_x((uint8_t)(a >> 16)); sf_x((uint8_t)(a >> 8)); sf_x((uint8_t)a); }
/* Wait for BUSY to clear; 0 after ~3 s (a 64 KB block erase is 2 s at most). */
static int sf_wait(void){
    for (uint32_t i = 0; i < 3000000u; i++){
        sf_cs(1); sf_x(0x05); uint8_t s = sf_x(0); sf_cs(0);
        if (!(s & 1u)) return 1;
    }
    return 0;
}
static void sf_wren(void){ sf_cs(1); sf_x(0x06); sf_cs(0); }
static void sf_read(uint32_t a, uint8_t *b, uint32_t n){
    sf_cs(1); sf_cmd_a(0x03, a);
    for (uint32_t i = 0; i < n; i++) b[i] = sf_x(0);
    sf_cs(0);
}
/* Program n bytes (within one 256-byte page) */
static int sf_prog(uint32_t a, const uint8_t *b, uint32_t n){
    sf_wren(); sf_cs(1); sf_cmd_a(0x02, a);
    for (uint32_t i = 0; i < n; i++) sf_x(b[i]);
    sf_cs(0);
    return sf_wait();
}
static int sf_erase64k(uint32_t a){ sf_wren(); sf_cs(1); sf_cmd_a(0xD8, a); sf_cs(0); return sf_wait(); }
/* Wake the chip (it may be in power-down), wait out an operation a reset interrupted, read the ID.
 * Usable: a JEDEC capacity code for 1 MB .. 16 MB (3-byte addressing). */
static int sf_detect(void){
    sf_cs(1); sf_x(0xAB); sf_cs(0);
    delay(200);                                                      /* tRES1 3 us */
    sf_cs(1); sf_x(0x9F); uint32_t id = (uint32_t)sf_x(0) << 16; id |= (uint32_t)sf_x(0) << 8; id |= sf_x(0); sf_cs(0);
    uint32_t c = id & 0xFFu;
    if (!id || id == 0xFFFFFFu || c < 0x14u || c > 0x18u) return 0;
    return sf_wait();
}

/* ---------------- CRC-32 (fwimg.h) on the CRC unit ---------------- */
static void crc_start(void){
    RCC->AHB1ENR |= RCC_AHB1ENR_CRCEN; (void)RCC->AHB1ENR;
    CRC->INIT = 0xFFFFFFFFu;
    CRC->POL = 0x04C11DB7u;
    CRC->CR = CRC_CR_REV_IN_0 | CRC_CR_REV_IN_1 | CRC_CR_REV_OUT | CRC_CR_RESET;
}
static uint32_t crc_end(void){ return ~CRC->DR; }
/* The image in MCU flash, fw_info_t.crc read as 0 */
static uint32_t crc_mcu(uint32_t size){
    crc_start();
    const uint32_t *p = (const uint32_t *)FW_APP_BASE;
    for (uint32_t o = 0; o < size; o += 4u) CRC->DR = (o == FW_INFO_CRC_OFF) ? 0u : p[o / 4u];
    return crc_end();
}
static uint32_t crc_words(const uint32_t *w, uint32_t n){ crc_start(); for (uint32_t i = 0; i < n; i++) CRC->DR = w[i]; return crc_end(); }
static uint32_t g_buf[64];                                           /* 256 bytes */
/* The image in a slot, fw_info_t.crc read as 0 */
static uint32_t crc_slot(uint32_t slot, uint32_t size){
    crc_start();
    for (uint32_t o = 0; o < size; o += sizeof g_buf){
        uint32_t n = size - o < sizeof g_buf ? size - o : sizeof g_buf;
        sf_read(slot + FW_SLOT_DATA + o, (uint8_t *)g_buf, n);
        for (uint32_t i = 0; i < n / 4u; i++) CRC->DR = (o + 4u * i == FW_INFO_CRC_OFF) ? 0u : g_buf[i];
    }
    return crc_end();
}

/* ---------------- records ---------------- */
static const fw_info_t *app_info(void){ return (const fw_info_t *)(FW_APP_BASE + FW_INFO_OFF); }
static int size_ok(uint32_t s){ return s >= FW_INFO_OFF + sizeof(fw_info_t) && s <= FW_APP_MAX && !(s & 7u); }
/* The firmware in MCU flash: record, CRC, and a stack pointer and reset vector that make sense */
static int app_ok(void){
    const fw_info_t *i = app_info();
    if (i->magic != FW_INFO_MAGIC || !size_ok(i->size)) return 0;
    const uint32_t *v = (const uint32_t *)FW_APP_BASE;
    if (v[0] < 0x20000400u || v[0] > 0x20008000u || (v[0] & 3u)) return 0;
    if (!(v[1] & 1u) || v[1] < FW_APP_BASE + FW_INFO_OFF || v[1] >= FW_APP_BASE + i->size) return 0;
    return crc_mcu(i->size) == i->crc;
}
static int slot_hdr(uint32_t slot, fw_slot_t *h){
    sf_read(slot, (uint8_t *)h, sizeof *h);
    return h->magic == FW_SLOT_MAGIC && size_ok(h->size) && crc_words(&h->magic, 5) == h->hcrc;
}
/* The image in a slot matches its header, and carries a matching fw_info_t */
static int slot_img_ok(uint32_t slot, const fw_slot_t *h){
    fw_info_t i;
    sf_read(slot + FW_SLOT_DATA + FW_INFO_OFF, (uint8_t *)&i, sizeof i);
    if (i.magic != FW_INFO_MAGIC || i.size != h->size || i.crc != h->crc) return 0;
    return crc_slot(slot, h->size) == h->crc;
}
static void slot_state(uint32_t slot, uint32_t st){
    sf_prog(slot + __builtin_offsetof(fw_slot_t, state), (const uint8_t *)&st, 4);
}

/* ---------------- MCU flash ---------------- */
static void fl_wait(void){ while (FLASH->SR & FLASH_SR_BSY) { } }
static void fl_unlock(void){
    fl_wait();
    if (FLASH->CR & FLASH_CR_LOCK){ FLASH->KEYR = 0x45670123u; FLASH->KEYR = 0xCDEF89ABu; }
    FLASH->SR = FLASH->SR;                                           /* clear old error flags */
}
static void fl_lock(void){
    FLASH->CR = 0; FLASH->CR = FLASH_CR_LOCK;
    /* the caches may still hold what was there before: flush them before anything reads it */
    uint32_t acr = FLASH->ACR;
    FLASH->ACR = acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
    FLASH->ACR = (acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN)) | FLASH_ACR_ICRST | FLASH_ACR_DCRST;
    FLASH->ACR = acr;
}
/* Copy `size` bytes from an SPI slot into the firmware area; 1 if the CRC then matches */
static int install(uint32_t slot, const fw_slot_t *h){
    uint32_t pages = (h->size + FW_PAGE - 1u) / FW_PAGE, first = (FW_APP_BASE - FW_BOOT_BASE) / FW_PAGE;
    fl_unlock();
    for (uint32_t p = 0; p < pages; p++){
        FLASH->CR = FLASH_CR_PER | ((first + p) << FLASH_CR_PNB_Pos);
        FLASH->CR |= FLASH_CR_STRT;
        fl_wait();
    }
    FLASH->CR = 0;
    for (uint32_t o = 0; o < h->size; o += sizeof g_buf){
        uint32_t n = h->size - o < sizeof g_buf ? h->size - o : sizeof g_buf;
        sf_read(slot + FW_SLOT_DATA + o, (uint8_t *)g_buf, n);
        for (uint32_t i = 0; i < n / 4u; i += 2u){
            FLASH->CR = FLASH_CR_PG;
            *(volatile uint32_t *)(FW_APP_BASE + o + 4u * i) = g_buf[i];
            *(volatile uint32_t *)(FW_APP_BASE + o + 4u * i + 4u) = g_buf[i + 1u];
            fl_wait();
        }
    }
    fl_lock();
    return app_ok() && app_info()->crc == h->crc;
}
/* Copy the running firmware into slot PREV; 1 if it reads back right */
static int backup(void){
    const fw_info_t *i = app_info();
    fw_slot_t h = { FW_SLOT_MAGIC, i->size, i->crc, i->version, i->board, 0, 0xFFFFFFFFu, 0xFFFFFFFFu };
    h.hcrc = crc_words(&h.magic, 5);
    if (!sf_erase64k(FW_SLOT_PREV) || !sf_erase64k(FW_SLOT_PREV + 0x10000u)) return 0;
    for (uint32_t o = 0; o < h.size; o += 256u){
        uint32_t n = h.size - o < 256u ? h.size - o : 256u;
        if (!sf_prog(FW_SLOT_PREV + FW_SLOT_DATA + o, (const uint8_t *)(FW_APP_BASE + o), n)) return 0;
    }
    if (crc_slot(FW_SLOT_PREV, h.size) != h.crc) return 0;
    if (!sf_prog(FW_SLOT_PREV, (const uint8_t *)&h, sizeof h)) return 0;   /* header, state still RECV */
    slot_state(FW_SLOT_PREV, FW_ST_OK);
    return 1;
}
static int restore_prev(void){
    fw_slot_t p;
    if (!slot_hdr(FW_SLOT_PREV, &p) || p.state != FW_ST_OK || !slot_img_ok(FW_SLOT_PREV, &p)) return 0;
    return install(FW_SLOT_PREV, &p);
}

/* ---------------- leaving ---------------- */
static void iwdg_start(void){                                        /* LSI 32 kHz / 256 x 4096: ~32 s */
    IWDG->KR = 0xCCCCu; IWDG->KR = 0x5555u;
    IWDG->PR = 6u; IWDG->RLR = 0xFFFu;
    while (IWDG->SR) { }
    IWDG->KR = 0xAAAAu;
}
static void periph_reset(void){
    RCC->APB2RSTR |= RCC_APB2RSTR_SPI1RST; RCC->APB2RSTR &= ~RCC_APB2RSTR_SPI1RST;
    RCC->AHB2RSTR |= RCC_AHB2RSTR_GPIOARST; RCC->AHB2RSTR &= ~RCC_AHB2RSTR_GPIOARST;
    RCC->AHB1RSTR |= RCC_AHB1RSTR_CRCRST; RCC->AHB1RSTR &= ~RCC_AHB1RSTR_CRCRST;
    RCC->APB2ENR &= ~RCC_APB2ENR_SPI1EN; RCC->AHB2ENR &= ~RCC_AHB2ENR_GPIOAEN; RCC->AHB1ENR &= ~RCC_AHB1ENR_CRCEN;
    PWR->CR1 &= ~PWR_CR1_DBP;
    RCC->APB1ENR1 &= ~(RCC_APB1ENR1_RTCAPBEN | RCC_APB1ENR1_PWREN);
}
__attribute__((noreturn)) static void start(uint32_t base){
    const uint32_t *v = (const uint32_t *)base;
    __disable_irq();
    SCB->VTOR = base;
    __set_MSP(v[0]);
    __enable_irq();
    ((void (*)(void))v[1])();
    for (;;) { }
}
__attribute__((noreturn)) static void start_rom(void){
    periph_reset();
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; (void)RCC->APB2ENR;
    SYSCFG->MEMRMP = 1u;                                             /* system memory at 0 */
    start(FW_ROM_BASE);
}

static uint32_t bkp_take(void){
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN | RCC_APB1ENR1_RTCAPBEN; (void)RCC->APB1ENR1;
    uint32_t r = TAMP->BKP0R;
    if (r){ PWR->CR1 |= PWR_CR1_DBP; TAMP->BKP0R = 0; }
    return r;
}

void Reset_Handler(void){
    for (uint32_t *p = &_sbss; p < &_ebss; p++) *p = 0;
    uint32_t req = bkp_take();
    if (req == FW_REQ_ROM) start_rom();
    sf_init();
    int flash = sf_detect(), trial = 0;
#ifdef BOOT_TEST_NOFLASH                                             /* test: as on a board without one */
    flash = 0;
#endif
    if (flash){
        fw_slot_t n;
        int nv = slot_hdr(FW_SLOT_NEW, &n);
        if (req == FW_REQ_PREV){
            if (restore_prev() && nv && (n.state == FW_ST_TRIAL || n.state == FW_ST_OK)) slot_state(FW_SLOT_NEW, FW_ST_FAIL);
        } else if (nv){
            const fw_info_t *i = app_info();
            if (n.state == FW_ST_PEND){
                if (!slot_img_ok(FW_SLOT_NEW, &n)) slot_state(FW_SLOT_NEW, FW_ST_FAIL);
                else if (app_ok() && i->crc != n.crc && !backup()) slot_state(FW_SLOT_NEW, FW_ST_FAIL);  /* no backup, no install */
                else { slot_state(FW_SLOT_NEW, FW_ST_INST); n.state = FW_ST_INST; }
            }
            if (n.state == FW_ST_INST){
                if (slot_img_ok(FW_SLOT_NEW, &n) && install(FW_SLOT_NEW, &n)){ slot_state(FW_SLOT_NEW, FW_ST_TRIAL); n.state = FW_ST_TRIAL; }
                else { slot_state(FW_SLOT_NEW, FW_ST_FAIL); restore_prev(); }
            }
            if (n.state == FW_ST_TRIAL){
                if (!app_ok() || i->crc != n.crc) slot_state(FW_SLOT_NEW, FW_ST_FAIL);   /* replaced over SWD meanwhile */
                else if (__builtin_popcount(~n.tries) < (int)FW_TRIES){
                    uint32_t t = n.tries & (n.tries - 1u);                /* use one more try */
                    sf_prog(FW_SLOT_NEW + __builtin_offsetof(fw_slot_t, tries), (const uint8_t *)&t, 4);
                    trial = 1;
                } else { slot_state(FW_SLOT_NEW, FW_ST_FAIL); restore_prev(); }   /* never confirmed: roll back */
            }
        }
    }
    if (!app_ok() && flash){                                         /* damaged: reinstall what we have */
        fw_slot_t n;
        if (!(slot_hdr(FW_SLOT_NEW, &n) && (n.state == FW_ST_OK || n.state == FW_ST_TRIAL)
              && slot_img_ok(FW_SLOT_NEW, &n) && install(FW_SLOT_NEW, &n)))
            restore_prev();
    }
    if (flash) sf_wait();
    int ok = app_ok();
    periph_reset();
    if (!ok) start_rom();                                            /* nothing to run: USB DFU */
    if (trial) iwdg_start();
    start(FW_APP_BASE);
}
