/* diag.c - bring-up diagnostics for the UHF tag front end.
 * UART commands (115200 8N1), one character each:
 *   ?  banner            s  ADC statistics over 16384 samples (min / max / mean, 12-bit counts)
 *   h  MOD high (open)   l  MOD low (short)
 *   c  capture: wait for the carrier, trigger on the first dip, store CAP_N 8-bit samples
 *      (447 ns apart), then dump them as hex.
 *      Reply: "CAP <n> <mean_at_trigger>\n<hex...>\nEND\n"   or   "CAP TIMEOUT mean=<m>\n"
 *   x  as 'c' but with no trigger (free-running snapshot)
 */
#include "board.h"

#define CAP_N 24000u
static uint8_t cap[CAP_N];

static void banner(void){
    uart_puts("\r\nUHFTAG-DIAG g431 sysclk=");
    uart_putu(board_sysclk_hz);
    uart_puts(board_hse_ok ? " HSE" : " HSI");
    uart_puts(" adc_ns=");
    uart_putu(ADC_SAMPLE_NS);
    uart_puts("\r\n");
}

static void stats(void){
    uint32_t mn = 0xFFFF, mx = 0, sum = 0;
    for (uint32_t i = 0; i < 16384u; i++){
        uint32_t v = adc_wait_sample();
        if (v < mn) mn = v;
        if (v > mx) mx = v;
        sum += v;
    }
    uart_puts("ADC min="); uart_putu(mn);
    uart_puts(" max=");    uart_putu(mx);
    uart_puts(" mean=");   uart_putu(sum / 16384u);
    uart_puts(" mod=");    uart_putu((GPIOA->ODR >> MOD_PIN) & 1u);
    uart_puts("\r\n");
}

static void capture(int immediate){
    uint32_t avg16 = 0;                 /* IIR mean, scaled x16 */
    uint32_t trig_mean = 0;
    uint32_t n_above = 0;
    int triggered = immediate;
    __disable_irq();
    if (!immediate){
        for (uint32_t t = 0; t < 18000000u; t++){           /* ~8 s */
            uint32_t v = adc_wait_sample();
            uint32_t mean = avg16 >> 4;
            /* carrier counts as present once the mean has stayed above 120 counts (~100 mV) */
            if (mean > 120u){
                if (n_above < 1000000u) n_above++;
                if (n_above > 1000u && v < (mean >> 1)){ triggered = 1; trig_mean = mean; break; }
            } else {
                n_above = 0;
            }
            avg16 += v - mean;
        }
    }
    if (triggered){
        for (uint32_t i = 0; i < CAP_N; i++) cap[i] = (uint8_t)(adc_wait_sample() >> 4);
    }
    __enable_irq();
    if (!triggered){ uart_puts("CAP TIMEOUT mean="); uart_putu(avg16 >> 4); uart_puts("\r\n"); return; }
    uart_puts("CAP "); uart_putu(CAP_N); uart_putc(' '); uart_putu(trig_mean); uart_puts("\r\n");
    for (uint32_t i = 0; i < CAP_N; i++){
        uart_puthex(cap[i], 2);
        if ((i & 63u) == 63u) uart_puts("\r\n");
    }
    uart_puts("\r\nEND\r\n");
}

/* ---- on-chip amplifier: OPAMP1 non-inverting PGA from PA1, output routed internally to ADC1_IN13 ---- */
static void adc_select(uint32_t ch, uint32_t smp){
    ADC1->CR |= ADC_CR_ADSTP;
    while (ADC1->CR & ADC_CR_ADSTP) { }
    ADC1->SMPR1 = (smp << ADC_SMPR1_SMP2_Pos);
    ADC1->SMPR2 = (smp << ADC_SMPR2_SMP13_Pos);
    ADC1->SQR1 = (ch << ADC_SQR1_SQ1_Pos);
    ADC1->CR |= ADC_CR_ADSTART;
}
static uint32_t adc_mean(uint32_t n){
    uint32_t sum = 0;
    for (uint32_t i = 0; i < 64u; i++) (void)adc_wait_sample();
    for (uint32_t i = 0; i < n; i++) sum += adc_wait_sample();
    return sum / n;
}
static void opamp_on(uint32_t gain_code){               /* 3 = x16, 5 = x64 */
    uint32_t base = OPAMP_CSR_OPAMPxEN | OPAMP_CSR_OPAMPINTEN | (2u << OPAMP_CSR_VMSEL_Pos) |
                    (gain_code << OPAMP_CSR_PGGAIN_Pos) | OPAMP_CSR_USERTRIM | (16u << OPAMP_CSR_TRIMOFFSETN_Pos);
    adc_select(13u, 5u);                                /* 92.5-cycle sampling for the internal channel */
    uint32_t best = 0, best_err = 0xFFFFFFFFu;
    uart_puts("TRIM:");
    for (uint32_t tr = 0; tr < 32u; tr++){
        OPAMP1->CSR = base | (tr << OPAMP_CSR_TRIMOFFSETP_Pos);
        for (volatile uint32_t i = 0; i < 400000u; i++) { }
        uint32_t m = adc_mean(4096u);
        uart_putc(' '); uart_putu(m);
        uint32_t err = (m > 600u) ? (m - 600u) : (600u - m);
        if (err < best_err){ best_err = err; best = tr; }
    }
    OPAMP1->CSR = base | (best << OPAMP_CSR_TRIMOFFSETP_Pos);
    for (volatile uint32_t i = 0; i < 400000u; i++) { }
    uart_puts("\r\nOPAMP gain_code="); uart_putu(gain_code);
    uart_puts(" trim="); uart_putu(best);
    uart_puts(" idle_mean="); uart_putu(adc_mean(16384u));
    uart_puts("\r\n");
}
/* Fast low-gain buffer for waveform capture: PGA x2 (code 0) or x4 (code 1), factory trim,
 * high-speed mode, 6.5-cycle sampling -> 447 ns per sample. */
static void opamp_fast(uint32_t gain_code){
    OPAMP1->CSR = OPAMP_CSR_OPAMPxEN | OPAMP_CSR_OPAMPINTEN | OPAMP_CSR_HIGHSPEEDEN |
                  (2u << OPAMP_CSR_VMSEL_Pos) | (gain_code << OPAMP_CSR_PGGAIN_Pos);
    adc_select(13u, 1u);
    for (volatile uint32_t i = 0; i < 400000u; i++) { }
    uart_puts("FAST gain_code="); uart_putu(gain_code);
    uart_puts(" idle_mean="); uart_putu(adc_mean(16384u));
    uart_puts("\r\n");
}
/* Capture triggered by the carrier coming up: 32 consecutive samples above `thr` counts. */
static void capture_rise(uint32_t thr){
    uint32_t run = 0; int triggered = 0;
    __disable_irq();
    for (uint32_t t = 0; t < 36000000u; t++){           /* ~16 s */
        if (adc_wait_sample() > thr){ if (++run >= 32u){ triggered = 1; break; } } else run = 0;
    }
    if (triggered) for (uint32_t i = 0; i < CAP_N; i++) cap[i] = (uint8_t)(adc_wait_sample() >> 4);
    __enable_irq();
    if (!triggered){ uart_puts("CAP TIMEOUT mean=0\r\n"); return; }
    uart_puts("CAP "); uart_putu(CAP_N); uart_putc(' '); uart_putu(thr); uart_puts("\r\n");
    for (uint32_t i = 0; i < CAP_N; i++){
        uart_puthex(cap[i], 2);
        if ((i & 63u) == 63u) uart_puts("\r\n");
    }
    uart_puts("\r\nEND\r\n");
}
static void opamp_off(void){
    OPAMP1->CSR = 0;
    adc_select(2u, 1u);
    uart_puts("DIRECT\r\n");
}

volatile uint8_t g_cmd;      /* debugger-writable command byte (see tools/tagser.py) */

int main(void){
    board_init();
    banner();
    for (;;){
        int c = uart_getc_nb();
        if (c < 0 && g_cmd){ c = g_cmd; g_cmd = 0; }      /* command mailbox, written over SWD */
        if (c < 0) continue;
        switch (c){
        case '?': banner(); break;
        case 's': stats(); break;
        case 'h': MOD_OPEN();  uart_puts("MOD=1\r\n"); break;
        case 'l': MOD_SHORT(); uart_puts("MOD=0\r\n"); break;
        case 'c': capture(0); break;
        case 'x': capture(1); break;
        case 'O': opamp_on(5u); break;      /* PGA x64 (carrier must be OFF: trims the idle level) */
        case 'o': opamp_on(3u); break;      /* PGA x16 */
        case 'A': opamp_off(); break;
        case 'G': opamp_fast(0u); break;    /* x2 fast buffer */
        case 'F': opamp_fast(1u); break;    /* x4 fast buffer */
        case 'r': capture_rise(200u); break;
        case 'R': capture_rise(600u); break;
        default: break;
        }
    }
}
