/* Motor-control peripherals of the MC56F83789 as used with the
 * FRDM-MC-LVPMSM power stage: eFlexPWM A (submodules 0-2 drive phases
 * A-C), the 12-bit cyclic ADC, comparator C (DC-bus over-current) and
 * the crossbar that connects them. Word addresses (X memory); C reaches
 * them with DSC_REG16(). */
#ifndef MOTOR_HW_H
#define MOTOR_HW_H
#include "mc56f83789.h"

/* eFlexPWM A: submodule n registers at PWMA_SM(n) + offset. */
#define PWMA_BASE       0xE600
#define PWMA_SM(n)      (PWMA_BASE + 0x30 * (n))
#define PWM_CNT         0x00
#define PWM_INIT        0x01
#define PWM_CTRL2       0x02
#define PWM_CTRL        0x03
#define PWM_VAL0        0x05
#define PWM_VAL1        0x07
#define PWM_VAL2        0x09
#define PWM_VAL3        0x0B
#define PWM_VAL4        0x0D
#define PWM_VAL5        0x0F
#define PWM_OCTRL       0x11
#define PWM_STS         0x12
#define PWM_TCTRL       0x15
#define PWM_DISMAP0     0x16
#define PWM_DISMAP1     0x17
#define PWM_DTCNT0      0x18
#define PWM_DTCNT1      0x19
#define PWMA_OUTEN      (PWMA_BASE + 0xC0)
#define PWMA_MASK       (PWMA_BASE + 0xC1)
#define PWMA_SWCOUT     (PWMA_BASE + 0xC2)
#define PWMA_DTSRCSEL   (PWMA_BASE + 0xC3)
#define PWMA_MCTRL      (PWMA_BASE + 0xC4)
#define PWMA_FCTRL0     (PWMA_BASE + 0xC6)
#define PWMA_FSTS0      (PWMA_BASE + 0xC7)
#define PWMA_FFILT0     (PWMA_BASE + 0xC8)
#define PWMA_FCTRL20    (PWMA_BASE + 0xCA)

#define PWM_CTRL_FULL       0x0400      /* reload every full cycle */
#define PWM_CTRL2_SLAVE     0x0206      /* clock, reload and sync from submodule 0 */
#define PWM_TCTRL_VAL4      0x0010      /* OUT_TRIG0 on VAL4 */
#define PWM_OUTEN_ALL       0x0770      /* A and B outputs of submodules 0-2 */
#define PWM_MCTRL_RUN       0x0700      /* submodules 0-2 run */
#define PWM_MCTRL_LDOK      0x0007
#define PWM_FCTRL0_SAFE     0x1010      /* fault 0 active high, safe (manual) recovery */
#define PWM_FSTS0_FFLAG0    0x0001
#define PWM_FSTS0_FFULL0    0x0010
#define PWM_FFILT0_INIT     0x0714

/* Cyclic ADC. */
#define ADC_BASE        0xE500
#define ADC_CTRL1       (ADC_BASE + 0x00)
#define ADC_CTRL2       (ADC_BASE + 0x01)
#define ADC_CLIST1      (ADC_BASE + 0x04)
#define ADC_CLIST2      (ADC_BASE + 0x05)
#define ADC_CLIST3      (ADC_BASE + 0x06)
#define ADC_CLIST4      (ADC_BASE + 0x07)
#define ADC_SDIS        (ADC_BASE + 0x08)
#define ADC_STAT        (ADC_BASE + 0x09)
#define ADC_RSLT(k)     (ADC_BASE + 0x0E + (k))
#define ADC_PWR         (ADC_BASE + 0x4E)
#define ADC_PWR2        (ADC_BASE + 0x53)
#define ADC_SDIS2       (ADC_BASE + 0x5A)
#define ADC_CTRL1_TRIG_PARALLEL 0x0005  /* SMODE: triggered parallel */
#define ADC_CTRL1_EOSIE0        0x0800
#define ADC_CTRL1_SYNC0         0x1000
#define ADC_CTRL2_DIV4          0x0003  /* ADC clock = bus / 4 = 25 MHz */
#define ADC_CTRL2_SIMULT        0x0040
#define ADC_CTRL2_SYNC1         0x1000
#define ADC_STAT_EOSI0          0x0800
#define ADC_PWR_UP              0x01A4  /* PD0 = PD1 = 0, power-up delay 26 */
#define ADC_PWR_PSTS            0x0C00

/* Comparator C: DC-bus current (CMPC_IN3) against its 6-bit DAC. */
#define CMPC_BASE       0xE030
#define CMPC_CR0        (CMPC_BASE + 0)
#define CMPC_CR1        (CMPC_BASE + 1)
#define CMPC_FPR        (CMPC_BASE + 2)
#define CMPC_SCR        (CMPC_BASE + 3)
#define CMPC_DACCR      (CMPC_BASE + 4)
#define CMPC_MUXCR      (CMPC_BASE + 5)

/* Crossbar A: SELn holds the inputs of outputs 2n (bits 5:0) and 2n+1
 * (bits 13:8). */
#define XBARA_BASE      0xE340
#define XBARA_SEL(n)    (XBARA_BASE + (n))
#define XB_IN_CMPC_OUT  14
#define XB_IN_PWMA0_TRG 28              /* with SIM_PWM_SEL bit 8 set */
/* outputs: 12 = ADCA_SYNC (SEL6 low), 29 = PWMA fault 0 (SEL14 high) */

/* SIM registers not in mc56f83789.inc. */
#define SIM_IPS0        (SIM_BASE + 0x29)
#define SIM_PWM_SEL     (SIM_BASE + 0x4C)
#define PCE0_GPIOA_BIT  0x0040
#define PCE0_GPIOB_BIT  0x0020
#define PCE0_GPIOE_BIT  0x0004
#define PCE0_GPIOF_BIT  0x0002
#define PCE2_ADC        0x0080
#define PCE2_CMPC       0x0400
#define PCE3_PWMA012    0x00E0

/* INTC: ADC conversion complete (converter A) is vector 30, priority in
 * IPR2 bits 11:10. */
#define INTC_IPR2       (INTC_BASE + 2)
#define INTC_IPR2_ADC_CC0_MASK 0x0C00
#define INTC_IPR2_ADC_CC0_L2   0x0C00

/* Board: SW2 on GPIOF15 (low when pressed); red LED GPIOF8, green F9. */
#define SW2_MASK        0x8000
#define LED_RED_MASK    0x0100

/* Scales of the FRDM-MC-LVPMSM (20 mOhm shunts): ADC full scale. */
#define I_MAX_A         8.25            /* +-8.25 A over the ADC range */
#define U_DCB_MAX_V     60.8            /* 0..60.8 V over the ADC range */

/* PWM: 100 MHz / 10000 = 10 kHz, center-aligned (-5000..4999). */
#define PWM_HALF        5000
#define PWM_DEADTIME    100             /* 1 us */
#endif
