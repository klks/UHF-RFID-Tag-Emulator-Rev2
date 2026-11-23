#include "board.h"

uint32_t board_sysclk_hz = 16000000u;
uint8_t  board_hse_ok = 0;

static void delay_loops(volatile uint32_t n){ while (n--) { } }

static void clock_init(void){
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR5 &= ~PWR_CR5_R1MODE;                            /* range 1 boost: needed above 150 MHz */
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_4WS | FLASH_ACR_PRFTEN;

    RCC->CR |= RCC_CR_HSEON;
    for (uint32_t i = 0; i < 200000u; i++) { if (RCC->CR & RCC_CR_HSERDY) { board_hse_ok = 1; break; } }

    /* 170 MHz = (8 MHz / 2) * 85 / 2   or   (16 MHz HSI / 4) * 85 / 2 */
    uint32_t src = board_hse_ok ? RCC_PLLCFGR_PLLSRC_HSE : RCC_PLLCFGR_PLLSRC_HSI;
    uint32_t m   = board_hse_ok ? 2u : 4u;
    RCC->PLLCFGR = src | ((m - 1u) << RCC_PLLCFGR_PLLM_Pos) | (85u << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) { }

    /* switch through AHB/2 as the reference manual requires for >80 MHz steps */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE) | RCC_CFGR_HPRE_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }
    delay_loops(2000);
    RCC->CFGR &= ~RCC_CFGR_HPRE;                            /* AHB /1, APB1 /1, APB2 /1 */
    board_sysclk_hz = 170000000u;
}

void board_init(void){
    clock_init();
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_ADC12EN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;

    /* PA1 stays analog (reset state). PA8 push-pull output, very high speed, start HIGH. */
    GPIOA->BSRR = (1u << MOD_PIN);
    GPIOA->OSPEEDR |= (3u << (2 * MOD_PIN));
    GPIOA->MODER = (GPIOA->MODER & ~(3u << (2 * MOD_PIN))) | (1u << (2 * MOD_PIN));
    /* PA9 / PA10 = USART1 (AF7) */
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~0x00000FF0u) | 0x00000770u;
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 18) | (3u << 20))) | (2u << 18) | (2u << 20);
    /* RX pull-up: with the USB-serial adapter unplugged a floating PA10 picked up noise and
     * crosstalk from TX, and the console answered a stream of junk lines with ERR. */
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << 20)) | (1u << 20);

    USART1->BRR = (board_sysclk_hz + 57600u) / 115200u;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;

    /* ADC1 channel 2 (PA1), clock = HCLK/4 = 42.5 MHz, 6.5-cycle sampling, continuous */
    ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~ADC_CCR_CKMODE) | (3u << ADC_CCR_CKMODE_Pos);
    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |= ADC_CR_ADVREGEN;
    delay_loops(20000);
    ADC1->CR |= ADC_CR_ADCAL;
    while (ADC1->CR & ADC_CR_ADCAL) { }
    delay_loops(100);
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    while (!(ADC1->ISR & ADC_ISR_ADRDY)) { }
    ADC1->SMPR1 = (1u << ADC_SMPR1_SMP2_Pos);               /* 6.5 cycles */
    ADC1->SQR1 = (2u << ADC_SQR1_SQ1_Pos);                  /* one conversion: channel 2 */
    ADC1->CFGR = ADC_CFGR_CONT | ADC_CFGR_OVRMOD;
    ADC1->CR |= ADC_CR_ADSTART;
}

/* PA4 CS, PA5 SCK, PA7 MOSI driven, PA6 MISO input with pull-down; SPI mode 0, about 1 MHz. */
static uint8_t spi_bb(uint8_t out){
    uint8_t in = 0;
    for (int i = 7; i >= 0; i--){
        GPIOA->BSRR = (out >> i & 1u) ? (1u << 7) : (1u << (7 + 16));
        delay_loops(40);
        GPIOA->BSRR = 1u << 5;                                   /* SCK rising: both sides sample */
        in = (uint8_t)(in << 1 | ((GPIOA->IDR >> 6) & 1u));
        delay_loops(40);
        GPIOA->BSRR = 1u << (5 + 16);
    }
    return in;
}
uint32_t board_flash_id(void){
    const uint32_t m = (3u << 8) | (3u << 10) | (3u << 12) | (3u << 14);   /* PA4-PA7 */
    uint32_t moder = GPIOA->MODER, pupdr = GPIOA->PUPDR;
    GPIOA->BSRR = (1u << 4) | (1u << (5 + 16)) | (1u << (7 + 16));         /* CS high, SCK / MOSI low */
    GPIOA->PUPDR = (pupdr & ~m) | (2u << 12);                              /* MISO pull-down */
    GPIOA->MODER = (moder & ~m) | (1u << 8) | (1u << 10) | (1u << 14);     /* PA6 input */
    delay_loops(2000);
    GPIOA->BRR = 1u << 4; spi_bb(0xAB); GPIOA->BSRR = 1u << 4;             /* release power-down */
    delay_loops(20000);                                                    /* tRES1 3 us, plenty */
    GPIOA->BRR = 1u << 4;
    spi_bb(0x9F);
    uint32_t id = (uint32_t)spi_bb(0) << 16;
    id |= (uint32_t)spi_bb(0) << 8;
    id |= spi_bb(0);
    GPIOA->BSRR = 1u << 4;
    GPIOA->MODER = moder; GPIOA->PUPDR = pupdr;                            /* back to analog, no pulls */
    return id == 0xFFFFFFu ? 0u : id;
}

void spi1_init(void){
    const uint32_t m = (3u << 8) | (3u << 10) | (3u << 12) | (3u << 14);   /* PA4-PA7 */
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN; (void)RCC->APB2ENR;
    GPIOA->BSRR = 1u << 4;                                                 /* CS high first */
    GPIOA->PUPDR &= ~m;
    GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~m) | (1u << 8) | (1u << 10) | (1u << 12) | (1u << 14);   /* medium */
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFFFu << 20)) | (5u << 20) | (5u << 24) | (5u << 28);   /* AF5 */
    GPIOA->MODER = (GPIOA->MODER & ~m) | (1u << 8) | (2u << 10) | (2u << 12) | (2u << 14);
    SPI1->CR1 = 0;
    SPI1->CR2 = (7u << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH;                    /* 8-bit, RXNE at 1 byte */
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (2u << SPI_CR1_BR_Pos);   /* /8, mode 0 */
    SPI1->CR1 |= SPI_CR1_SPE;
}

void uart_putc(char c){ while (!(USART1->ISR & USART_ISR_TXE)) { } USART1->TDR = (uint8_t)c; }
void uart_puts(const char *s){ while (*s) uart_putc(*s++); }
void uart_putu(uint32_t v){
    char b[11]; int n = 0;
    do { b[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) uart_putc(b[--n]);
}
void uart_puthex(uint32_t v, int digits){
    for (int i = digits - 1; i >= 0; i--) uart_putc("0123456789ABCDEF"[(v >> (4 * i)) & 0xF]);
}
int uart_getc_nb(void){
    uint32_t isr = USART1->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    if (isr & USART_ISR_RXNE) return (int)(USART1->RDR & 0xFF);
    return -1;
}
