/* Board support (see board.h), from dsp56800ex-open-toolchain's bench/board.c.
 *
 * Clock: master oscillator = 48 MHz RC / 6 = 8 MHz,
 * PLL x50 = 400 MHz, MSTR_2X = PLL / 2 = 200 MHz, core and bus = 100 MHz,
 * flash = MSTR_2X / 8 = 25 MHz.
 *
 * Cycle counter: quad timer A channel 0 counts the bus clock (= core
 * clock), channel 1 is cascaded on its roll-over. Reading channel 0's
 * counter latches channel 1 into its hold register, so the pair reads as
 * one 32-bit value. */
#include "board.h"
#include "mc56f83789.h"

#define TMRA_BASE   0xE140
#define TMR_CH(n)   (TMRA_BASE + 0x10 * (n))
#define TMR_COMP1   0
#define TMR_LOAD    3
#define TMR_HOLD    4
#define TMR_CNTR    5
#define TMR_CTRL    6
#define TMR_SCTRL   7
#define TMR_CMPLD1  8
#define TMR_CSCTRL  10
#define TMR_CTRL_CM_RISING   (1 << 13)
#define TMR_CTRL_CM_CASCADE  (7 << 13)
#define TMR_CTRL_PCS_BUS     (8 << 9)   /* IP bus clock / 1 */
#define TMR_CTRL_PCS_CNTR0   (4 << 9)   /* counter 0 output */
#define TMR_CTRL_LENGTH      (1 << 5)   /* reload at compare */
#define PCE0_TA0    0x8000
#define PCE0_TA1    0x4000

#define OCCS_CTRL_LCKON   0x0080
#define OCCS_STAT_LCK0    0x0020
#define OCCS_STAT_LCK1    0x0040
#define OCCS_STAT_ZSRCS   0x0003
#define OCCS_DIVBY_PLLDB  0x003F

#define UART_RATE_100MHZ  ((108 << 3) | 4)   /* 200 MHz / (16 * 108.5) = 115207 baud */

/* Console UART: QSCI2 (GPIOD5/D6), or with BOARD_QSCI0 also QSCI0 (TXD0
 * on GPIOC2, RXD0 on GPIOC3), which the motor-control examples use. */
#ifdef BOARD_QSCI0
#define CON_BASE          QSCI0_BASE
#else
#define CON_BASE          QSCI2_BASE
#endif

/* Console log in RAM, readable with the probe (tools/dsc-gdb: x/s bench_log). */
#define LOG_SIZE 3072
char bench_log[LOG_SIZE];
volatile uint16_t bench_log_len;

void __dsc_putchar(char c)
{
    if (bench_log_len < LOG_SIZE)
        bench_log[bench_log_len++] = c;
    if (c == '\n')
        __dsc_putchar('\r');
    while (!(DSC_REG16(CON_BASE + QSCI_STAT) & QSCI_STAT_TDRE))
        ;
    DSC_REG16(CON_BASE + QSCI_DATA) = c;
#ifdef BOARD_QSCI0
    while (!(DSC_REG16(QSCI2_BASE + QSCI_STAT) & QSCI_STAT_TDRE))
        ;
    DSC_REG16(QSCI2_BASE + QSCI_DATA) = c;          /* and QSCI2, the default routing */
#endif
}

static void clock_100mhz(void)
{
    /* Master oscillator: 48 MHz RC / 6 = 8 MHz. Don't rely on the reset
     * value: this chip comes out of reset with the full 48 MHz RC
     * (PRECS = 3), and the PLL can't lock at 48 MHz x 50. */
    DSC_REG16(SIM_MISC0) |= SIM_MISC0_IRC48M_EN;
    DSC_REG16(OCCS_CTRL) = (DSC_REG16(OCCS_CTRL) & ~(OCCS_CTRL_PRECS | OCCS_CTRL_ZSRC)) |
                           OCCS_CTRL_PLLPD;
    __asm__ volatile("nop\n nop\n nop\n nop\n nop\n nop");
    DSC_REG16(OCCS_DIVBY) = (DSC_REG16(OCCS_DIVBY) & ~OCCS_DIVBY_PLLDB) | (50 - 1);
    DSC_REG16(OCCS_CTRL) |= OCCS_CTRL_LCKON;
    DSC_REG16(OCCS_CTRL) &= ~OCCS_CTRL_PLLPD;
    while (!(DSC_REG16(OCCS_STAT) & OCCS_STAT_LCK0))
        ;
    while (!(DSC_REG16(OCCS_STAT) & OCCS_STAT_LCK1))
        ;
    DSC_REG16(OCCS_DIVBY) &= ~OCCS_DIVBY_COD;
    DSC_REG16(OCCS_CTRL) |= OCCS_CTRL_ZSRC;
    while ((DSC_REG16(OCCS_STAT) & OCCS_STAT_ZSRCS) != 1)
        ;
}

void board_init(void)
{
    clock_100mhz();
    DSC_REG16(SIM_PCE0) |= PCE0_TA0 | PCE0_TA1 | PCE0_GPIOD;
#ifdef BOARD_QSCI0
    DSC_REG16(SIM_PCE0) |= 0x0010;                  /* GPIOC */
    DSC_REG16(SIM_PCE1) |= 0x1000;                  /* QSCI0 */
    DSC_REG16(SIM_PCR) |= 0x2000;                   /* QSCI0 from the 2x bus clock */
    DSC_REG16(SIM_BASE + 0x1B) = (DSC_REG16(SIM_BASE + 0x1B) & ~0x00F0) | 0x0080;  /* GPSCL: C3 = RXD0 */
    DSC_REG16(GPIOC_BASE + GPIO_PER) |= 0x000C;
    DSC_REG16(SIM_PCE1) |= PCE1_QSCI2;
    DSC_REG16(SIM_PCR) |= SIM_PCR_SCI2_CR;
    DSC_REG16(UART_PORT + GPIO_PER) |= UART_PIN_MASK;
    DSC_REG16(QSCI2_BASE + QSCI_RATE) = UART_RATE_100MHZ;
    DSC_REG16(QSCI2_BASE + QSCI_CTRL1) = QSCI_CTRL1_TE | QSCI_CTRL1_RE;
#else
    DSC_REG16(SIM_PCE1) |= PCE1_QSCI2;
    DSC_REG16(SIM_PCR) |= SIM_PCR_SCI2_CR;
    DSC_REG16(UART_PORT + GPIO_PER) |= UART_PIN_MASK;
#endif
    DSC_REG16(CON_BASE + QSCI_RATE) = UART_RATE_100MHZ;
    DSC_REG16(CON_BASE + QSCI_CTRL1) = QSCI_CTRL1_TE | QSCI_CTRL1_RE;

    /* Set every register that matters: CSCTRL was found at 0x211 after
     * reset (COMP1 reloaded from CMPLD1 on each compare). */
    for (int ch = 0; ch < 2; ch++) {
        DSC_REG16(TMR_CH(ch) + TMR_CTRL) = 0;
        DSC_REG16(TMR_CH(ch) + TMR_SCTRL) = 0;
        DSC_REG16(TMR_CH(ch) + TMR_CSCTRL) = 0;
        DSC_REG16(TMR_CH(ch) + TMR_CMPLD1) = 0xFFFF;
    }
    DSC_REG16(TMR_CH(0) + TMR_LOAD) = 0;
    DSC_REG16(TMR_CH(1) + TMR_LOAD) = 0;
    DSC_REG16(TMR_CH(0) + TMR_COMP1) = 0xFFFF;
    DSC_REG16(TMR_CH(1) + TMR_COMP1) = 0xFFFF;
    DSC_REG16(TMR_CH(0) + TMR_CNTR) = 0;
    DSC_REG16(TMR_CH(1) + TMR_CNTR) = 0;
    DSC_REG16(TMR_CH(1) + TMR_CTRL) = TMR_CTRL_CM_CASCADE | TMR_CTRL_PCS_CNTR0 | TMR_CTRL_LENGTH;
    DSC_REG16(TMR_CH(0) + TMR_CTRL) = TMR_CTRL_CM_RISING | TMR_CTRL_PCS_BUS | TMR_CTRL_LENGTH;
}

uint32_t cycles(void)
{
    uint16_t lo = DSC_REG16(TMR_CH(0) + TMR_CNTR);
    uint16_t hi = DSC_REG16(TMR_CH(1) + TMR_HOLD);
    return (uint32_t)hi << 16 | lo;
}
