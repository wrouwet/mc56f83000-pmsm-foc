/* pmsm-foc: 3-phase PMSM control on the MC56F83000-EVK with the
 * FRDM-MC-LVPMSM power stage, written from scratch in fixed point.
 *
 * 10 kHz PWM; the ADC samples the three phase currents and the DC-bus
 * voltage at the start of each PWM period (low-side shunts conducting),
 * and its end-of-scan interrupt runs the fast loop. Control modes:
 *   - scalar (V/f): open-loop rotating voltage vector
 *   - current FOC with an open-loop angle (start-up)
 *   - sensorless speed FOC: back-EMF observer in the estimated d-q frame
 *     and a tracking (PLL) observer for angle and speed
 * Protection: comparator C on the DC-bus current trips PWM fault 0 in
 * hardware; the fast loop trips on phase current and DC-bus voltage.
 *
 * Commands on the UART (115200 8N1, tools/uart-console) and SW2:
 *   r run   s stop   + / - speed   m mode   c clear fault   ? status
 *   i identify Rs and Ld at standstill (applied when plausible)
 *   p motor data, gains (and Ke while running sensorless)
 *   w speed step test (running sensorless at 40-80 Hz): +40 Hz and back
 *     without the reference ramp, logged (tools/speed_report.py), with an
 *     inertia estimate from the steps
 *   a live inertia estimate sets the speed-loop gains: on (default) / off
 *   d demo on/off: the default at power-up; runs a speed profile in
 *     sensorless FOC forever (both directions, with stops and restarts)
 *     and restarts 3 s after a fault. */

#include <stdint.h>
#include "board.h"
#include "motor_hw.h"
#include "foc.h"
#include "motor_params.h"
#include "ident.h"
#include "params_cmd.h"
#include "inertia.h"
#include "autotune.h"
#include "startup.h"
#include "saliency.h"
#include "store.h"

/* Demo profile: electrical Hz (0 = stopped, SONG: the song below at the
 * direction it runs in) and duration in 0.2 s ticks (the song: its own). */
#define SONG 999
static const struct { int16_t hz; uint16_t ticks; } demo[] = {
    {1, 15}, {2, 20}, {10, 15}, {20, 15}, {60, 25}, {100, 20}, {120, 20}, {40, 25}, {80, 20}, {SONG, 0}, {0, 15},
    {-1, 15}, {-2, 20}, {-10, 15}, {-20, 15}, {-60, 25}, {-100, 20}, {-40, 20}, {0, 15},
};

/* The demo's song: Ode to Joy (Beethoven), every note a step of the speed
 * reference. The motor's tone follows its speed, so the notes are speeds:
 * C at 60 Hz el, the tune spans G 45 to G 90 Hz. A note repeated is struck
 * again by a short dip a whole tone down. Semitones from C, length in
 * eighths. */
#define SONG_C_HZ       60.0f
#define SONG_8TH_MS     200
#define SONG_DIP_MS     50
static const int8_t song[][2] = {
    {4, 2}, {4, 2}, {5, 2}, {7, 2}, {7, 2}, {5, 2}, {4, 2}, {2, 2},
    {0, 2}, {0, 2}, {2, 2}, {4, 2}, {4, 3}, {2, 1}, {2, 4},
    {4, 2}, {4, 2}, {5, 2}, {7, 2}, {7, 2}, {5, 2}, {4, 2}, {2, 2},
    {0, 2}, {0, 2}, {2, 2}, {4, 2}, {2, 3}, {0, 1}, {0, 4},
    {2, 2}, {2, 2}, {4, 2}, {0, 2}, {2, 2}, {4, 1}, {5, 1}, {4, 2}, {0, 2},
    {2, 2}, {4, 1}, {5, 1}, {4, 2}, {2, 2}, {0, 2}, {2, 2}, {-5, 4},
    {4, 2}, {4, 2}, {5, 2}, {7, 2}, {7, 2}, {5, 2}, {4, 2}, {2, 2},
    {0, 2}, {0, 2}, {2, 2}, {4, 2}, {2, 3}, {0, 1}, {0, 4},
};
#define N_SONG (sizeof song / sizeof song[0])
/* 2^(n / 12), n = -5 .. 7 */
static const float semitone[] = {0.74915f, 0.79370f, 0.84090f, 0.89090f, 0.94387f, 1.0f, 1.05946f,
                                 1.12246f, 1.18921f, 1.25992f, 1.33484f, 1.41421f, 1.49831f};
#define N_DEMO (sizeof demo / sizeof demo[0])
#ifndef DEMO_AUTOSTART
#define DEMO_AUTOSTART 1        /* make CFLAGS=-DDEMO_AUTOSTART=0: outputs stay off at boot */
#endif

/* Motor data and tuning (defaults in motor_params.c, the motor data
 * updated by identification) and the gains computed from them. Changed
 * only while stopped; foc_init copies the gains at each start. */
static motor_t motor;
static tuning_t tuning;
static foc_gains_t gains;

/* Identification (command i): the two d currents of the Rs test. */
#define IDENT_I1        AMPS(0.5)
#define IDENT_I2        AMPS(1.0)
#define SAL_U           ((int16_t)(2.0 / FOC_U_SCALE * 32768 + 0.5))     /* saliency test: 2 V */
static ident_t ident;
static volatile uint16_t ident_req;
/* Saliency test (command h): runs in ST_IDENT like ident, sal_mode set. */
static sal_t sal;
static volatile uint16_t sal_mode;
static volatile int16_t sal_done;          /* 1 measured, -2 fault */
static uint16_t sal_al;                     /* alignment angle: +90 degrees per run */
static uint16_t sal_auto;                   /* commissioning: then the start */
static volatile int16_t ident_done;         /* 1 measured, -1 unusable, -2 fault */
/* Commissioning: the first start after reset identifies Rs and Ld, then
 * the saliency (Lq; HFI start if enough), then starts as asked
 * (ident_auto, sal_auto); Ke follows from the observer while running. The defaults only have to be close enough to start. */
static uint16_t commissioned, ident_auto, ident_tries;

/* Speed step test and inertia estimate (command w; spd_auto: a probe of
 * the autotuner). */
static spdtest_t spd;
static volatile uint16_t spd_on, spd_done, spd_auto;
/* Start log (command l, then r): speed estimate and iq reference at 1 kHz
 * from the end of the alignment, in the step test's buffer. */
static volatile uint16_t slog_on, slog_idx, slog_sw, slog_div, slog_done;
/* Live inertia estimate and the speed loop autotuner (always running;
 * with adapt, the speed gains follow them). */
static jlive_t jl;
static autotune_t at;
static uint16_t adapt = 1;
/* Start-up parameters from the live model (startup.h); start_new: set by
 * the fast loop at each sensorless start. */
static startup_t su;
/* HFI's error map, learned (hl_n: samples so far). */
static uint32_t hl_n;
static uint32_t cl_n;                       /* cogging feedforward: samples learned */
/* Rs while running (ident.h rsp_*): every 60 s at a steady 40-100 Hz on
 * the back-EMF; rs0: the value at commissioning (temperature rise). */
static rsp_t rsp;
/* Learned parameters in flash (store.h): st as loaded at boot (st_ok), the
 * learned-so-far mask saved last (st_mask) and when (st_age, 0.2 s). */
static store_t st;
static uint16_t st_ok, st_mask, st_age;
static volatile uint16_t rs_on, rs_done;
static float rs0;
static uint16_t rs_n;
static volatile uint16_t start_new;
/* The song's next speed (Hz << 16), applied as a step by the fast loop. */
static volatile int32_t song_ref;
static volatile uint16_t song_new;

/* ---- Limits ---- */
#define I_TRIP_A        4.0             /* phase current trip (software) */
#define U_DCB_MIN_V     18.0
#define U_DCB_MAX_TRIP  30.0

#define Q15(x)          ((int16_t)((x) * 32768.0 + ((x) < 0 ? -0.5 : 0.5)))
#define AMPS(a)         Q15((a) / I_MAX_A)
#define VOLTS_DCB(v)    ((int16_t)((v) / U_DCB_MAX_V * 32760.0))

/* The states from ST_ALIGN on drive the outputs. */
enum state { ST_STOP, ST_CALIB, ST_FAULT, ST_ALIGN, ST_RUN, ST_BENCH, ST_IDENT };
enum mode { MODE_SCALAR, MODE_FOC_OPENLOOP, MODE_FOC_SENSORLESS, N_MODES };
static const char *const mode_name[] = {"scalar V/f", "current FOC, open-loop angle",
                                        "sensorless speed FOC"};
enum fault { F_OVERCURRENT_HW = 1, F_OVERCURRENT = 2, F_UNDERVOLT = 4, F_OVERVOLT = 8,
             F_STALL = 16 };

/* Shared with the fast loop. */
static volatile uint16_t state = ST_STOP;
static volatile uint16_t mode = MODE_FOC_SENSORLESS;
static volatile uint16_t faults;
static volatile int16_t speed_req_hz = 30;  /* electrical Hz, set from the UART */
static volatile uint16_t req_frac;          /* its fraction, 1/65536 Hz (the song, 0.1 Hz steps) */
static volatile uint16_t run_req;
static volatile uint32_t isr_count;
static volatile uint16_t isr_cycles, isr_cycles_max;

static int32_t off_a, off_b, off_c;         /* current offsets (raw << 8 sums) */

/* ---- Benchmark (command b): the metrics of TI's SPRACL1B ----
 * Latency: PWM counter right after the new duty is written, counted from
 * the ADC trigger (the sampling instant). Current-loop frequency response:
 * at standstill, rotor aligned by a d-axis bias current, a sine on the
 * d-axis current reference; single-bin DFT sums of the reference and the
 * measured current per frequency (the host computes gain and phase).
 * Step: a d-axis current step, recorded sample by sample. */
#define FS_HZ           10000L              /* current-loop sampling rate */
#define BENCH_BIAS      AMPS(0.6)
#define BENCH_AMP       AMPS(0.3)
#define BENCH_STEP      AMPS(0.5)
#define TRIG_COUNT      (-PWM_HALF + 20)    /* PWM counter at the ADC trigger */
static const uint16_t bench_hz[] = {50, 100, 150, 200, 300, 400, 500, 700, 1000, 1300, 1600,
                                    2000, 2500, 3000, 3500, 4000, 4500, 5500, 6500, 7500, 8500, 9500};
#define BENCH_NF (sizeof bench_hz / sizeof bench_hz[0])
static volatile uint16_t bench_req, bench_done, bench_phase, bench_fi, bench_nf;
static uint32_t bench_ph, bench_inc;
static int32_t bench_n, bench_len, bench_ticks;
static int32_t b_rs[BENCH_NF], b_rc[BENCH_NF], b_ys[BENCH_NF], b_yc[BENCH_NF], b_len[BENCH_NF];
static uint32_t b_inc[BENCH_NF];                /* set up by the main loop */
#define STEP_PRE        8
#define STEP_LEN        72
static int16_t step_buf[STEP_LEN];
static volatile int16_t lat_min = 32767, lat_max, lat_last;
static volatile int16_t ent_min = 32767, ent_max;    /* PWM counts from the trigger to the ISR entry */
static volatile int16_t st_ref, st_cur;              /* ... to the end of bench_ref, of foc_current (max) */
#define PWM_NOW() ((int16_t)((int16_t)DSC_REG16(PWMA_SM(0) + PWM_CNT) - TRIG_COUNT))
static uint16_t calib_n;
static uint16_t timer;                      /* fast-loop ticks in a state */
static foc_t foc;

/* Telemetry, written by the fast loop. */
static volatile int16_t t_udc, t_ia, t_ib, t_ic, t_ipk, t_speed, t_obs, t_ed, t_iq;
/* Undervoltage diagnostics: lowest Udc while the outputs run (since the
 * last status line), dips shorter than UV_SAMPLES, the current dip. */
#define UV_SAMPLES      5
static volatile int16_t t_udc_min = 32767;
static volatile uint16_t uv_glitch, uv_run;

static void pwm_outputs(int on)
{
    DSC_REG16(PWMA_OUTEN) = on ? PWM_OUTEN_ALL : 0;
}

static void pwm_duty(const int16_t d[3])
{
    /* d: 0..32767 = 0..100 % high side; center-aligned around 0. */
    for (int16_t k = 0; k < 3; k++) {
        int16_t h = (int16_t)(((int32_t)d[k] * PWM_HALF) >> 15);
        DSC_REG16(PWMA_SM(k) + PWM_VAL2) = (uint16_t)-h;
        DSC_REG16(PWMA_SM(k) + PWM_VAL3) = (uint16_t)h;
    }
    DSC_REG16(PWMA_MCTRL) = PWM_MCTRL_RUN | PWM_MCTRL_LDOK;
    /* Latency as TI measures it: PWM counter right after the update. */
    int16_t l = (int16_t)((int16_t)DSC_REG16(PWMA_SM(0) + PWM_CNT) - TRIG_COUNT);
    lat_last = l;
    if (l < lat_min)
        lat_min = l;
    if (l > lat_max)
        lat_max = l;
}

static void pwm_init(void)
{
    static const int16_t half[3] = {16384, 16384, 16384};
    DSC_REG16(SIM_PCE3) |= PCE3_PWMA012;
    DSC_REG16(PWMA_OUTEN) = 0;
    for (int16_t k = 0; k < 3; k++) {
        uint16_t sm = PWMA_SM(k);
        DSC_REG16(sm + PWM_CTRL2) = k ? PWM_CTRL2_SLAVE : 0;
        DSC_REG16(sm + PWM_CTRL) = PWM_CTRL_FULL;
        DSC_REG16(sm + PWM_INIT) = (uint16_t)-PWM_HALF;
        DSC_REG16(sm + PWM_VAL0) = 0;
        DSC_REG16(sm + PWM_VAL1) = PWM_HALF - 1;
        DSC_REG16(sm + PWM_VAL4) = (uint16_t)(-PWM_HALF + 20);   /* ADC trigger */
        DSC_REG16(sm + PWM_VAL5) = 0;
        DSC_REG16(sm + PWM_OCTRL) = 0;
        DSC_REG16(sm + PWM_TCTRL) = k ? 0 : PWM_TCTRL_VAL4;
        DSC_REG16(sm + PWM_DISMAP0) = 0xFF11;   /* fault 0 disables A and B */
        DSC_REG16(sm + PWM_DISMAP1) = 0xFF00;
        DSC_REG16(sm + PWM_DTCNT0) = PWM_DEADTIME;
        DSC_REG16(sm + PWM_DTCNT1) = PWM_DEADTIME;
        DSC_REG16(sm + PWM_STS) = 0xFFFF;
    }
    DSC_REG16(PWMA_MASK) = 0;
    DSC_REG16(PWMA_SWCOUT) = 0;
    DSC_REG16(PWMA_DTSRCSEL) = 0;
    DSC_REG16(PWMA_FFILT0) = PWM_FFILT0_INIT;
    DSC_REG16(PWMA_FCTRL20) = 0;
    DSC_REG16(PWMA_FCTRL0) = PWM_FCTRL0_SAFE;
    DSC_REG16(PWMA_FSTS0) = PWM_FSTS0_FFULL0 | PWM_FSTS0_FFLAG0;
    pwm_duty(half);
    /* Pins GPIOE0-5: PWMA_0B, 0A, 1B, 1A, 2B, 2A (mux 0). */
    DSC_REG16(SIM_PCE0) |= PCE0_GPIOE_BIT;
    DSC_REG16(GPIOE_BASE + GPIO_PER) |= 0x003F;
}

static void adc_init(void)
{
    DSC_REG16(SIM_PCE2) |= PCE2_ADC;
    DSC_REG16(SIM_PCE0) |= PCE0_GPIOA_BIT | PCE0_GPIOB_BIT;
    DSC_REG16(GPIOA_BASE + GPIO_PER) |= 0x0007;       /* ANA0 Ia, ANA1 Ic (unused), ANA2 Udc */
    DSC_REG16(GPIOB_BASE + GPIO_PER) |= 0x000D;       /* ANB0 Ib, ANB2 Idc, ANB3 Ic */
    DSC_REG16(ADC_CTRL1) = 0x4000;                    /* STOP0 while configuring */
    DSC_REG16(ADC_CTRL2) = ADC_CTRL2_DIV4 | ADC_CTRL2_SIMULT | ADC_CTRL2_SYNC1;
    /* Two conversions per converter, so the scan (and the fast loop's
     * start) ends sooner: converter A S0 ANA0 (Ia), S1 ANA2 (Udc);
     * converter B S8 ANB0 (Ib), S9 ANB3 (Ic). */
    DSC_REG16(ADC_CLIST1) = 0x2220;
    DSC_REG16(ADC_CLIST2) = 0x2222;
    DSC_REG16(ADC_CLIST3) = 0x88B8;
    DSC_REG16(ADC_CLIST4) = 0x8888;
    DSC_REG16(ADC_SDIS) = 0xFCFC;
    DSC_REG16(ADC_SDIS2) = 0xFFFF;
    DSC_REG16(ADC_PWR) = ADC_PWR_UP;
    while (DSC_REG16(ADC_PWR) & ADC_PWR_PSTS)
        ;
    DSC_REG16(ADC_STAT) = ADC_STAT_EOSI0;
    DSC_REG16(ADC_CTRL1) = ADC_CTRL1_TRIG_PARALLEL | ADC_CTRL1_EOSIE0 | ADC_CTRL1_SYNC0;
}

static void protection_init(void)
{
    /* Comparator C: CMPC_IN3 (DC-bus current) above DAC 63/64 of 3.3 V. */
    DSC_REG16(SIM_PCE2) |= PCE2_CMPC;
    DSC_REG16(CMPC_CR0) = 0x10;
    DSC_REG16(CMPC_FPR) = 0x01;
    DSC_REG16(CMPC_DACCR) = 0xBF;
    DSC_REG16(CMPC_MUXCR) = 0x9F;
    DSC_REG16(CMPC_CR1) = 0x11;
    /* Crossbar: CMPC_OUT -> PWMA fault 0 (out 29); PWMA0 OUT_TRIG0 (in 28)
     * -> ADCA_SYNC (out 12). SIM: fault 0 input from XB_OUT29, crossbar
     * input 28 from PWMA0. */
    DSC_REG16(SIM_IPS0) |= 0x0001;
    DSC_REG16(SIM_PWM_SEL) |= 0x0100;
    DSC_REG16(XBARA_SEL(14)) = (DSC_REG16(XBARA_SEL(14)) & 0x00FF) | (XB_IN_CMPC_OUT << 8);
    DSC_REG16(XBARA_SEL(6)) = (DSC_REG16(XBARA_SEL(6)) & 0xFF00) | XB_IN_PWMA0_TRG;
}

static void fault(uint16_t f)
{
    pwm_outputs(0);
    if (state == ST_IDENT) {
        if (sal_mode)
            sal_done = -2;
        else
            ident_done = -2;
    }
    faults |= f;
    state = ST_FAULT;
}

static int16_t abs16(int16_t x)
{
    return x < 0 ? (int16_t)-x : x;
}

/* The benchmark (command b), after the current loop: bench_meas takes the
 * DFT sums of this tick (the reference applied and the current measured),
 * then bench_ref sets the next tick's d reference (returns 0 when the
 * benchmark has just ended). */
static int16_t b_r, b_sn, b_cs = 32767;

__attribute__((noinline)) static int bench_ref(void)
{
    b_r = b_sn = 0;
    b_cs = 32767;
    bench_ticks++;
    if (bench_phase == 1) {                     /* align: ramp the d bias, hold */
        foc.id_ref = (int16_t)(bench_ticks < FS_HZ / 4 ? (int32_t)BENCH_BIAS * bench_ticks / (FS_HZ / 4)
                                                       : BENCH_BIAS);
        if (bench_ticks >= FS_HZ / 2) {
            bench_phase = 2;
            bench_fi = 0;
            bench_ticks = 0;
        }
    }
    if (bench_phase == 2) {                     /* sweep */
        if (bench_ticks == 1) {
            bench_inc = b_inc[bench_fi];
            bench_ph = 0;
            bench_len = b_len[bench_fi];
            bench_n = 0;
            b_rs[bench_fi] = b_rc[bench_fi] = b_ys[bench_fi] = b_yc[bench_fi] = 0;
        }
        uint16_t th = (uint16_t)(bench_ph >> 16);
        b_sn = foc_sin(th);
        b_cs = foc_cos(th);
        b_r = (int16_t)(((int32_t)BENCH_AMP * b_sn) >> 15);
        foc.id_ref = BENCH_BIAS + b_r;
        bench_ph += bench_inc;
    } else if (bench_phase == 4) {              /* step */
        if (bench_ticks > FS_HZ / 20 + STEP_PRE)
            foc.id_ref = BENCH_BIAS + BENCH_STEP;
        if (bench_ticks > FS_HZ / 20 && bench_ticks <= FS_HZ / 20 + STEP_LEN)
            step_buf[bench_ticks - FS_HZ / 20 - 1] = foc.id;
        if (bench_ticks > FS_HZ / 20 + STEP_LEN + FS_HZ / 20) {
            bench_phase = 5;
            pwm_outputs(0);
            state = ST_STOP;
            bench_req = 0;
            bench_done = 1;
            return 0;
        }
    }
    return 1;
}

__attribute__((noinline)) static void bench_meas(int16_t udc)
{
    foc.udc = udc;
    foc_update(&foc);
    if (bench_phase == 2 && bench_ticks > FS_HZ / 50) {
        /* After 20 ms to settle: DFT sums of the reference set in this
         * tick and the current measured in it (which the earlier
         * references produced), so the loop's delay is in the phase. */
        int16_t y = (int16_t)(foc.id - BENCH_BIAS);
        b_rs[bench_fi] += ((int32_t)b_r * b_sn) >> 12;
        b_rc[bench_fi] += ((int32_t)b_r * b_cs) >> 12;
        b_ys[bench_fi] += ((int32_t)y * b_sn) >> 12;
        b_yc[bench_fi] += ((int32_t)y * b_cs) >> 12;
        if (++bench_n >= bench_len) {
            bench_ticks = 0;
            if (++bench_fi >= bench_nf) {
                bench_phase = 4;
                foc.id_ref = BENCH_BIAS;
            }
        }
    }
}

/* Fast loop: ADC end of scan, 10 kHz. */
__attribute__((interrupt)) void __vec_30(void)
{
    int16_t ent = (int16_t)((int16_t)DSC_REG16(PWMA_SM(0) + PWM_CNT) - TRIG_COUNT);
    uint32_t t0 = cycles();
    if (state == ST_BENCH) {
        if (ent < ent_min)
            ent_min = ent;
        if (ent > ent_max)
            ent_max = ent;
    }
    int16_t ra = (int16_t)DSC_REG16(ADC_RSLT(0));
    int16_t udc = (int16_t)DSC_REG16(ADC_RSLT(1));
    int16_t rb = (int16_t)DSC_REG16(ADC_RSLT(8));
    int16_t rc = (int16_t)DSC_REG16(ADC_RSLT(9));
    DSC_REG16(ADC_STAT) = ADC_STAT_EOSI0;
    isr_count++;
    t_udc = udc;

    if (DSC_REG16(PWMA_FSTS0) & PWM_FSTS0_FFLAG0) {
        if (state != ST_STOP && state != ST_FAULT)
            fault(F_OVERCURRENT_HW);
        else
            faults |= F_OVERCURRENT_HW;
    }

    /* Phase currents (Q15 of I_MAX), positive into the motor: the
     * amplifiers' output rises with it (measured: 1 V on phase A gives
     * ia > 0, ib = ic < 0). */
    int16_t ia = (int16_t)(ra - (off_a >> 8));
    int16_t ib = (int16_t)(rb - (off_b >> 8));
    int16_t ic = (int16_t)(rc - (off_c >> 8));

    /* The current loop first, so the PWM gets its duties as early as
     * possible after the sampling (the latency TI's SPRACL1B measures);
     * protection and the rest follow. */
    /* The benchmark's reference for this tick was set at the end of the
     * previous one (bench_ref), so it adds nothing here. */
    int bench_on = state == ST_BENCH;
    int16_t t1 = PWM_NOW();
    if (state >= ST_ALIGN) {
        int16_t duty[3];
        foc_current(&foc, ia, ib, ic, duty);
        int16_t t2 = PWM_NOW();
        pwm_duty(duty);
        if (bench_on) {
            if (t1 > st_ref)
                st_ref = t1;
            if (t2 > st_cur)
                st_cur = t2;
        }
    }
    t_ia = ia;
    t_ib = ib;
    t_ic = ic;
    int16_t pk = abs16(ia);
    if (abs16(ib) > pk)
        pk = abs16(ib);
    if (abs16(ic) > pk)
        pk = abs16(ic);
    if (pk > t_ipk)
        t_ipk = pk;

    if (state >= ST_ALIGN) {
        if (udc < t_udc_min)
            t_udc_min = udc;
        if (pk > AMPS(I_TRIP_A))
            fault(F_OVERCURRENT);
        else if (udc < VOLTS_DCB(U_DCB_MIN_V)) {
            /* A real undervoltage lasts: UV_SAMPLES in a row trip, shorter
             * dips are counted (status line) but don't stop the motor. */
            if (++uv_run >= UV_SAMPLES)
                fault(F_UNDERVOLT);
        } else if (udc > VOLTS_DCB(U_DCB_MAX_TRIP))
            fault(F_OVERVOLT);
        if (udc >= VOLTS_DCB(U_DCB_MIN_V) && uv_run) {
            uv_glitch++;
            uv_run = 0;
        }
    } else
        uv_run = 0;

    switch (state) {
    case ST_STOP:
        if (run_req && !faults) {
            run_req = 0;
            off_a = off_b = off_c = 0;
            calib_n = 0;
            state = ST_CALIB;
        }
        break;
    case ST_CALIB:
        /* Offsets with the outputs off: 256 samples. */
        off_a += ra;
        off_b += rb;
        off_c += rc;
        if (++calib_n == 256 && bench_req) {
            foc_init(&foc, FOC_BENCH, &gains);
            foc.id_ref = foc.iq_ref = 0;
            bench_phase = 1;
            bench_ticks = 0;
            lat_min = 32767;
            lat_max = 0;
            ent_min = 32767;
            ent_max = 0;
            st_ref = st_cur = 0;
            state = ST_BENCH;
            pwm_outputs(1);
        } else if (calib_n == 256 && ident_req) {
            foc_init(&foc, FOC_BENCH, &gains);
            if (sal_mode == 2)
                sal_track_start(&sal, IDENT_I1, 9, IDENT_I2);         /* 90 degrees: the rotor stays */
            else if (sal_mode)
                sal_start(&sal, IDENT_I1, SAL_U, sal_al);
            else
                ident_start(&ident, IDENT_I1, IDENT_I2);
            ident_req = 0;
            state = ST_IDENT;
            pwm_outputs(1);
        } else if (calib_n == 256) {
            foc_init(&foc, mode == MODE_SCALAR ? FOC_SCALAR
                         : mode == MODE_FOC_OPENLOOP ? FOC_OPENLOOP : FOC_SENSORLESS, &gains);
            if (mode == MODE_FOC_SENSORLESS)
                start_new = 1;
            timer = 0;
            state = ST_ALIGN;
            pwm_outputs(1);
        }
        break;
    case ST_ALIGN:
    case ST_RUN: {
        if (song_new) {
            song_new = 0;
            speed_req_hz = (int16_t)(song_ref >> 16);
            req_frac = (uint16_t)song_ref;
            foc.spd_ref = song_ref;                 /* a step: no reference ramp */
        }
        foc.speed_req_hz = speed_req_hz;
        foc.speed_req_frac = req_frac;
        foc.udc = udc;
        foc_update(&foc);
        jl_push(&jl, &foc, (uint16_t)isr_count);
        if (spd_on && spdtest_tick(&spd, &foc, &speed_req_hz)) {
            spd_on = 0;
            spd_done = 1;
        }
        if (rs_on && state == ST_RUN && !foc.hfi && rsp_tick(&rsp, &foc)) {
            rs_on = 0;
            rs_done = 1;
        }
        if (state == ST_ALIGN && ++timer >= FOC_ALIGN_TICKS)
            state = ST_RUN;
        if (slog_on && state == ST_RUN && ++slog_div >= 10) {
            slog_div = 0;
            if (foc.sensorless && !slog_sw)
                slog_sw = slog_idx;
            spd.w[slog_idx] = foc.w_filt;
            spd.iq[slog_idx] = foc.iq_ref;
            if (++slog_idx >= SPD_N) {
                slog_on = 0;
                slog_done = 1;
            }
        }
        t_speed = foc.speed_hz;
        if (foc.stalled)
            fault(F_STALL);
        t_obs = (int16_t)(((int32_t)foc.w_filt * 400) >> 15);
        t_ed = foc.ed;
        t_iq = foc.iq;
        break;
    }
    case ST_BENCH:
        bench_meas(udc);
        bench_ref();                    /* the next tick's reference (or the end) */
        break;
    case ST_IDENT: {
        foc.udc = udc;
        foc_update(&foc);
        int r = sal_mode ? sal_step(&sal, &foc) : ident_step(&ident, &foc);
        if (r) {
            static const int16_t half[3] = {16384, 16384, 16384};
            pwm_outputs(0);
            pwm_duty(half);
            state = ST_STOP;
            if (sal_mode)
                sal_done = (int16_t)r;
            else
                ident_done = (int16_t)r;
        }
        break;
    }
    default:
        break;
    }
    uint16_t c = (uint16_t)(cycles() - t0);
    isr_cycles = c;
    if (c > isr_cycles_max)
        isr_cycles_max = c;
}

static int uart_getc(void)
{
    /* Both UARTs: QSCI2 is the EVK's default probe routing, QSCI0 the one
     * the motor-control jumper setting uses. */
    if (DSC_REG16(QSCI2_BASE + QSCI_STAT) & QSCI_STAT_RDRF)
        return DSC_REG16(QSCI2_BASE + QSCI_DATA) & 0xFF;
    if (DSC_REG16(QSCI0_BASE + QSCI_STAT) & QSCI_STAT_RDRF)
        return DSC_REG16(QSCI0_BASE + QSCI_DATA) & 0xFF;
    return -1;
}

/* Steady and well above the switch-over speed (Ke estimate). */
static int steady_ke(const foc_t *f, int16_t merge_hz)
{
    int16_t hz = f->speed_hz < 0 ? (int16_t)-f->speed_hz : f->speed_hz;
    return hz >= merge_hz + 10 && f->spd_ref == (int32_t)f->speed_req_hz << 16 && !spd_on;
}

/* A motor start (r, the demo): on the first one, identification first. */
static void request_run(void)
{
    if (!commissioned && !ident_req && ident_tries < 3) {
        ident_tries++;
        ident_auto = 1;
        ident_req = 1;
    }
    run_req = 1;
}

static void stop(void)
{
    static const int16_t half[3] = {16384, 16384, 16384};
    pwm_outputs(0);
    pwm_duty(half);
    rs_on = 0;                                      /* nor an Rs probe */
    if (spd_on) {
        spd_on = 0;                                 /* a step test can't finish */
        speed_req_hz = spd.s0;
        req_frac = 0;
        foc.iq_dist = 0;
    }
    if (state != ST_FAULT)
        state = ST_STOP;
}

/* Fixed-point values as text: x / 32768 * scale with two decimals. */
static void print_scaled(int16_t x, int16_t scale100)
{
    int32_t v = ((int32_t)x * scale100) >> 15;     /* hundredths */
    if (v < 0) {
        printf("-");
        v = -v;
    }
    printf("%ld.%02ld", (long)(v / 100), (long)(v % 100));
}

static void status(void)
{
    static const char *const sname[] = {"STOP", "CALIB", "FAULT", "ALIGN", "RUN", "BENCH", "IDENT"};
    printf("%s %s | Udc ", sname[state], mode_name[mode]);
    print_scaled(t_udc, (int16_t)(U_DCB_MAX_V * 100 * 32768.0 / 32760.0));
    if (req_frac) {                                 /* tenths below 2 Hz */
        int32_t t = ((((int32_t)speed_req_hz << 16) + req_frac) * 10 + 32768) >> 16;
        int32_t a = t < 0 ? -t : t;
        printf(" V | req %s%ld.%ld Hz el", t < 0 ? "-" : "", (long)(a / 10), (long)(a % 10));
    } else {
        printf(" V | req %d Hz el", speed_req_hz);
    }
    printf(" | est %d Hz el | Ipk ", t_speed);
    print_scaled(t_ipk, (int16_t)(I_MAX_A * 100));
    printf(" A | ia ");
    print_scaled(t_ia, (int16_t)(I_MAX_A * 100));
    printf(" ib ");
    print_scaled(t_ib, (int16_t)(I_MAX_A * 100));
    printf(" iq ");
    print_scaled(t_iq, (int16_t)(I_MAX_A * 100));
    printf(" | observer %d Hz, BEMF ", t_obs);
    print_scaled(t_ed, 3510);
    printf(" V | isr %u cyc | faults %x%s", isr_cycles, faults, foc.iff == 1 ? " | I/f" : foc.hfi ? " | HFI" : "");
    if (foc.iff == 1)
        printf(" lag %d deg, ripple %d (at entry %d), %u flips", (int16_t)((int32_t)foc.th_err * 180 / 102944),
               foc.hf_amp, foc.if_amp0, foc.if_flips);
    if (t_udc_min != 32767) {
        printf(" | Udc min ");
        print_scaled(t_udc_min, (int16_t)(U_DCB_MAX_V * 100 * 32768.0 / 32760.0));
        printf(" V");
    }
    printf(" | uv dips %u\n", uv_glitch);
    t_ipk = 0;
    t_udc_min = 32767;
}

/* Song player (main loop): note i, its start; dip: the re-strike before a
 * repeated note is under way. */
static uint16_t song_on, song_i, song_dip;
static int16_t song_sign;
static uint32_t song_next;

static void song_set(float hz)
{
    int32_t r = (int32_t)(hz * 65536.0f + 0.5f);
    song_ref = song_sign < 0 ? -r : r;
    song_new = 1;
}

static void song_note(void)
{
    song_set(SONG_C_HZ * semitone[song[song_i][0] + 5]);
    uint32_t ms = (uint32_t)song[song_i][1] * SONG_8TH_MS;
    song_dip = song_i + 1 < N_SONG && song[song_i + 1][0] == song[song_i][0];
    song_next += (song_dip ? ms - SONG_DIP_MS : ms) * (CORE_HZ / 1000);
}

static void song_start(void)
{
    song_sign = speed_req_hz < 0 ? -1 : 1;
    song_i = 0;
    song_next = cycles();
    song_on = 1;
    song_note();
    if (!slog_on && !slog_done) {
        slog_idx = slog_sw = slog_div = 0;      /* log its first 1.5 s */
        slog_on = 1;
    }
}

/* 1 while it plays; at the end, back to a whole-Hz request. */
static int song_tick(int run)
{
    if (!song_on)
        return 0;
    if (!run) {
        song_on = 0;
        if (state == ST_RUN) {
            song_ref = (int32_t)speed_req_hz << 16;
            song_new = 1;
        } else {
            song_new = 0;                           /* not for the next start */
        }
        return 0;
    }
    if ((int32_t)(cycles() - song_next) < 0)
        return 1;
    if (song_dip) {
        song_dip = 0;
        int16_t k = song[song_i][0] + 5 - 2;
        song_set(SONG_C_HZ * semitone[k < 0 ? 0 : k]);
        song_next += SONG_DIP_MS * (CORE_HZ / 1000);
        return 1;
    }
    if (++song_i >= N_SONG)
        return song_tick(0);
    song_note();
    return 1;
}

int main(void)
{
    board_init();
    DSC_REG16(SIM_PCE0) |= PCE0_GPIOF_BIT;
    printf("\npmsm-foc: Linix 45ZWN24-40 on FRDM-MC-LVPMSM, 10 kHz PWM\n");
    printf("commands: r run, s stop, +/- or =/_ speed (< > or , . by 1 Hz), m mode, c clear fault, d demo, ? status, i identify, p params,\n"
           "          w speed step test, a adaptation on/off, u autotune again, l log 1.5 s (or the next start),\n"
           "          h saliency test, j HFI test, g cogging feedforward on/off\n");
    motor = MOTOR_LINIX_45ZWN24_40;
    tuning = TUNING_DEFAULT;
    jl_init(&jl);
    tune_init(&at, tuning.ki_ratio, tuning.sp_weight);
    tune_start(&at);
    st_init(&su, &tuning);
    foc.h_learn = foc.c_learn = adapt;
    const char *e = foc_gains_compute(&gains, &motor, &tuning);
    if (e) {
        printf("default gains out of range: %s; stopped\n", e);
        for (;;)
            ;
    }
    st_ok = (uint16_t)store_load(&st);
    printf(st_ok ? "flash: learned parameters stored (used if the first identification matches)\n"
                 : "flash: no learned parameters stored\n");
    printf(DEMO_AUTOSTART ? "demo mode: on (sensorless speed FOC, speed profile forever)\n"
                          : "demo mode: off at boot (d starts it); t tests the inverter legs\n");
    pwm_init();
    adc_init();
    protection_init();
    /* The comparator's output can glitch while it powers up: let it
     * settle, then clear the fault flag it may have set. */
    for (uint32_t t0 = cycles(); cycles() - t0 < CORE_HZ / 1000;)
        ;
    DSC_REG16(PWMA_FSTS0) = PWM_FSTS0_FFULL0 | PWM_FSTS0_FFLAG0;
    DSC_REG16(INTC_VBA) = 0;
    DSC_REG16(INTC_IPR2) = (DSC_REG16(INTC_IPR2) & ~INTC_IPR2_ADC_CC0_MASK) | INTC_IPR2_ADC_CC0_L2;
    DSC_REG16(PWMA_MCTRL) = PWM_MCTRL_RUN | PWM_MCTRL_LDOK;   /* PWM runs, outputs off */
    __asm__ volatile("bfclr #$0300,SR");

    uint32_t next = cycles();
    uint16_t sw_prev = SW2_MASK;
    uint16_t demo_on = DEMO_AUTOSTART, demo_i = N_DEMO - 1, demo_left = 10, fault_wait = 0;   /* start after 2 s */
    for (;;) {
        int ch = uart_getc();
        uint16_t sw = DSC_REG16(GPIOF_BASE + 0x0A) & SW2_MASK;      /* RAWDATA */
        if (sw_prev && !sw)
            ch = state == ST_STOP ? 'r' : 's';
        sw_prev = sw;
        if (demo_on && (ch == 'r' || ch == 's' || ch == '+' || ch == '-' || ch == '<' || ch == '>' || ch == '=' || ch == '_' ||
                        ch == ',' || ch == '.' || ch == 'm' || ch == 'i' || ch == 'w')) {
            demo_on = 0;                                /* manual control */
            printf("demo off\n");
        }
        switch (ch) {
        case 'b':
            if (state == ST_RUN || state == ST_ALIGN)
                stop();
            if (state == ST_STOP && !bench_req && !ident_req) {
                printf("benchmark: rotor aligned, d-axis current sweep and step (about 4 s)\n");
                uint16_t nf = 0;
                while (nf < BENCH_NF && bench_hz[nf] * 22L < FS_HZ * 10)   /* below 0.45 fs */
                    nf++;
                bench_nf = nf;
                /* 0.1 s per frequency: a whole number of cycles, as all
                 * the frequencies are multiples of 10 Hz. */
                for (uint16_t i = 0; i < nf; i++) {
                    b_inc[i] = (uint32_t)bench_hz[i] * (uint32_t)(4294967296.0 / FS_HZ);
                    b_len[i] = FS_HZ / 10;
                }
                bench_done = 0;
                bench_req = 1;
                run_req = 1;
            }
            break;
        case 't':
            /* Inverter leg test: each half-bridge alone, then all three,
             * switching at 50 % duty for 2 ms. One leg alone can't drive
             * current through the motor, so a fault (comparator trip)
             * means shoot-through: a shorted switch in that leg. */
            if (state == ST_STOP && !faults) {
                static const char *const leg[] = {"A", "B", "C", "A+B+C"};
                static const uint16_t en[] = {0x0110, 0x0220, 0x0440, 0x0770};
                static const int16_t half[3] = {16384, 16384, 16384};
                pwm_duty(half);
                for (uint16_t k = 0; k < 4; k++) {
                    DSC_REG16(PWMA_FSTS0) = PWM_FSTS0_FFULL0 | PWM_FSTS0_FFLAG0;
                    t_ipk = 0;
                    DSC_REG16(PWMA_OUTEN) = en[k];
                    for (uint32_t t1 = cycles(); cycles() - t1 < CORE_HZ / 500;)
                        ;
                    DSC_REG16(PWMA_OUTEN) = 0;
                    uint16_t tripped = DSC_REG16(PWMA_FSTS0) & PWM_FSTS0_FFLAG0;
                    printf("leg test %s: %s, Udc ", leg[k], tripped ? "OVERCURRENT TRIP" : "ok");
                    print_scaled(t_udc, (int16_t)(U_DCB_MAX_V * 100 * 32768.0 / 32760.0));
                    printf(" V\n");
                    if (tripped)
                        break;
                    for (uint32_t t1 = cycles(); cycles() - t1 < CORE_HZ / 10;)
                        ;
                }
                DSC_REG16(PWMA_FSTS0) = PWM_FSTS0_FFULL0 | PWM_FSTS0_FFLAG0;
                faults = 0;
            } else {
                printf("leg test: stop first and clear faults (s, c)\n");
            }
            break;
        case 'd':
            demo_on = !demo_on;
            printf("demo %s\n", demo_on ? "on" : "off");
            if (!demo_on)
                stop();
            demo_i = N_DEMO - 1;
            demo_left = 5;
            break;
        case 'r':
            if (state == ST_STOP)
                request_run();
            break;
        case 'i':
            if (state == ST_RUN || state == ST_ALIGN)
                stop();
            if (state == ST_STOP && !faults && !bench_req && !ident_req) {
                printf("ident: rotor aligned on the d axis, Rs at 0.5 / 1.0 A, Ld from a voltage step (about 1.2 s)\n");
                ident_done = 0;
                ident_req = 1;
                run_req = 1;
            } else {
                printf("ident: stop first and clear faults (s, c)\n");
            }
            break;
        case 'h':
            if (state == ST_RUN || state == ST_ALIGN)
                stop();
            if (state == ST_STOP && !faults && !bench_req && !ident_req) {
                printf("saliency: rotor aligned, then +-2 V at 5 kHz along 36 angles (about 1 s)\n");
                sal_done = 0;
                sal_mode = 1;
                ident_req = 1;
                run_req = 1;
            } else {
                printf("saliency: stop first and clear faults (s, c)\n");
            }
            break;
        case 'j':
            if (state == ST_RUN || state == ST_ALIGN)
                stop();
            if (state == ST_STOP && !faults && !bench_req && !ident_req) {
                printf("HFI tracking test: rotor at 90 deg, estimate started 60/-60/30/-30/85 deg off, 0.3 s each\n");
                sal_done = 0;
                sal_mode = 2;
                ident_req = 1;
                run_req = 1;
            } else {
                printf("HFI test: stop first and clear faults (s, c)\n");
            }
            break;
        case 'g': {
            /* the cogging feedforward alone off / on (kept while off) */
            static int16_t cf_off[4];
            static uint16_t c_off;
            c_off = !c_off;
            for (uint16_t k = 0; k < 4; k++) {
                if (c_off) {
                    cf_off[k] = foc.cf[k];
                    foc.cf[k] = 0;
                } else {
                    foc.cf[k] = cf_off[k];
                }
            }
            foc.c_learn = !c_off && adapt;
            printf("cogging feedforward %s\n", c_off ? "off" : "on");
            break;
        }
        case 'a':
            adapt = !adapt;
            foc.h_learn = foc.c_learn = adapt;
            if (!adapt) {
                for (uint16_t k = 0; k < 4; k++)
                    foc.hc[k] = foc.cf[k] = 0;      /* HFI's error map, cogging off */
                hl_n = cl_n = 0;
                foc.g.kp_speed = gains.kp_speed;    /* back to the default gains */
                foc.g.ki_speed = gains.ki_speed;
                foc.g.spd_zf = gains.spd_zf;
                foc.g.spd_b = gains.spd_b;
            }
            params_print_jlive(&jl, &motor, adapt);
            break;
        case 'u':
            tune_start(&at);                          /* tune again from the values in use */
            params_print_autotune(&at, tuning.os_max);
            break;
        case 'w':
            if (state == ST_RUN && mode == MODE_FOC_SENSORLESS && foc.blend >= 2048 && !spd_on &&
                !spd_done && speed_req_hz >= 40 && speed_req_hz <= 80) {
                printf("speed step test: %d -> %d -> %d Hz el, 1.5 s\n", speed_req_hz,
                       speed_req_hz + 40, speed_req_hz);
                spdtest_start(&spd, speed_req_hz, (int16_t)(speed_req_hz + 40));
                spd_auto = 0;
                spd_on = 1;
            } else {
                printf("speed step test: run sensorless at a steady 40-80 Hz el first\n");
            }
            break;
        case 'l':
            if ((state == ST_STOP || state == ST_RUN) && !spd_on && !slog_on) {
                slog_idx = slog_sw = slog_div = 0;
                slog_on = 1;
                printf(state == ST_RUN ? "logging 1.5 s\n" : "start log armed: r to start\n");
            }
            break;
        case 'p':
            params_print(&motor, &gains);
            params_print_jlive(&jl, &motor, adapt);
            params_print_autotune(&at, tuning.os_max);
            params_print_startup(&su, gains.merge_hz);
            params_print_hfimap(foc.hc, hl_n);
            params_print_cogging(foc.cf, cl_n);
            params_print_rs(0, motor.rs, rs0, rs_n);
            printf("speed PI in use: kp %ld ki %ld zf %d b %d\n", (long)foc.g.kp_speed,
                   (long)foc.g.ki_speed, foc.g.spd_zf, foc.g.spd_b);
            /* Ke from the observer while it runs (diagnostic only). */
            if (state == ST_RUN && mode == MODE_FOC_SENSORLESS && (t_obs > gains.merge_hz || t_obs < -gains.merge_hz))
                params_print_ke(t_ed, t_obs);
            break;
        case 's':
            stop();
            break;
        case '+':
        case '=':                                   /* (no shift) */
            req_frac = 0;
            if (speed_req_hz < 120)
                speed_req_hz += 5;
            break;
        case '-':
        case '_':
            req_frac = 0;
            if (speed_req_hz > -120)
                speed_req_hz -= 5;
            break;
        case '>':                                   /* 1 Hz steps, 0.1 Hz below 2 Hz */
        case '.':
        case '<':
        case ',': {
            int32_t v = ((int32_t)speed_req_hz << 16) + req_frac;
            int up = ch == '>' || ch == '.';
            int32_t a = v < 0 ? -v : v;
            if (a < (2L << 16) || (a == (2L << 16) && (up ? v < 0 : v > 0))) {
                /* in exact tenths (ten steps of 6554 drift off a whole Hz) */
                int32_t t = (v * 10 + (v < 0 ? -32768 : 32768)) / 65536 + (up ? 1 : -1);
                v = (t * 65536 + (t < 0 ? -5 : 5)) / 10;
            } else {
                v = (((v + 32768) >> 16) + (up ? 1 : -1)) << 16;
            }
            if (v > (120L << 16))
                v = 120L << 16;
            if (v < -(120L << 16))
                v = -(120L << 16);
            speed_req_hz = (int16_t)(v >> 16);
            req_frac = (uint16_t)v;
            break;
        }
        case 'm':
            if (state == ST_STOP)
                mode = (uint16_t)((mode + 1) % N_MODES);
            break;
        case 'c':
            if (state == ST_FAULT || state == ST_STOP) {
                DSC_REG16(PWMA_FSTS0) = PWM_FSTS0_FFULL0 | PWM_FSTS0_FFLAG0;
                faults = 0;
                state = ST_STOP;
            }
            break;
        case '?':
            status();
            break;
        default:
            break;
        }
        if (ch > 0 && ch != '?' && ch != 'p')
            status();
        if (spd_done) {
            if (!spd_auto) {
                params_spd_report(&spd, &motor);
            } else if (!jl.a_used) {
                /* no inertia yet: the probe only excited the estimate */
            } else if (tune_result(&at, &spd, tuning.os_max) || at.state != AT_RUN) {
                params_print_autotune(&at, tuning.os_max);
            }
            spd_done = 0;
        }
        if (rs_done) {
            rs_done = 0;
            float r = rsp_result(&rsp);
            if (r > 0.5f * motor.rs && r < 2.0f * motor.rs) {
                /* into the motor data (smoothed), and the gains that use
                 * Rs, in the fast loop too (int16 writes; a pair half
                 * updated for one tick is harmless) */
                if (!rs0)
                    rs0 = motor.rs;
                motor_t mn = motor;
                foc_gains_t gn;
                mn.rs += 0.3f * (r - mn.rs);
                if (!foc_gains_compute(&gn, &mn, &tuning)) {
                    motor.rs = mn.rs;
                    gains.r_s = gn.r_s;
                    gains.kp_d = gn.kp_d;
                    gains.kp_q = gn.kp_q;
                    foc.g.r_s = gn.r_s;
                    foc.g.kp_d = foc.cpd.kp = gn.kp_d;
                    foc.g.kp_q = foc.cpq.kp = gn.kp_q;
                    rs_n++;
                }
            }
            params_print_rs(r, motor.rs, rs0, rs_n);
        }
        if (slog_done) {
            slog_done = 0;
            printf("START sw %u N %u\nSPDW", slog_sw, SPD_N);
            for (uint16_t k = 0; k < SPD_N; k++)
                printf(" %d", spd.w[k]);
            printf("\nSPDIQ");
            for (uint16_t k = 0; k < SPD_N; k++)
                printf(" %d", spd.iq[k]);
            printf("\nSPD END\n");
        }
        if (sal_done) {
            if (sal_mode == 2) {
                params_hfi_report(&sal, sal_done);
            } else {
                printf("saliency: aligned at %u deg\n", sal.al_ang * 10);
                params_sal_report(&sal, sal_done, &motor, &tuning, &gains);
                sal_al = (uint16_t)((sal_al + 9) % SAL_NANG);
            }
            int16_t d = sal_done;
            sal_done = 0;
            sal_mode = 0;
            if (sal_auto) {
                sal_auto = 0;
                if (d != -2 && !faults && state == ST_STOP)
                    run_req = 1;                    /* the start it came before */
            }
        }
        if (ident_done) {
            int16_t d = ident_done;
            ident_done = 0;
            params_ident_report(&ident, d, &motor, &tuning, &gains);
            if (d == 1 && st_ok && ident_auto) {
                if (store_matches(&st, &motor)) {
                    /* the same motor: what was learned, back (Rs, Ld as
                     * just measured) */
                    motor_t mn = motor;
                    foc_gains_t gn;
                    mn.lq = mn.ld * (st.motor.lq / st.motor.ld);
                    mn.ke = st.motor.ke;
                    if (!foc_gains_compute(&gn, &mn, &tuning)) {
                        motor = mn;
                        gains = gn;
                    }
                    rs0 = st.rs0;
                    for (uint16_t k = 0; k < 3; k++)
                        jl.theta[k] = st.j_theta[k];
                    jl.a_used = st.j_a;
                    jl.excited = JL_MIN_EXCITED;
                    tune_init(&at, st.at_r, st.at_b);
                    if (st.at_done)
                        at.state = AT_DONE;
                    else
                        tune_start(&at);
                    for (uint16_t k = 0; k < 4; k++) {
                        foc.cf[k] = st.cf[k];
                        foc.hc[k] = st.hc[k];
                    }
                    st_mask = 15;                   /* nothing new to save yet */
                    printf("flash: the same motor; learned parameters restored\n");
                } else {
                    printf("flash: a different motor (Rs / Ld); learning from scratch\n");
                }
                st_ok = 0;
            }
            if (d != -2)
                commissioned = 1;                   /* unusable: stays on the defaults */
            if (ident_auto) {
                ident_auto = 0;
                if (d != -2 && !faults && state == ST_STOP) {
                    /* then the saliency (Lq, HFI or not), then the start */
                    sal_auto = 1;
                    sal_done = 0;
                    sal_mode = 1;
                    ident_req = 1;
                    run_req = 1;
                }
            }
        }
        if (bench_done) {
            bench_done = 0;
            printf("BENCH fs %ld pwm_half %d trigger %d latency_counts min %d max %d (100 MHz)\n",
                   (long)FS_HZ, PWM_HALF, TRIG_COUNT, lat_min, lat_max);
            printf("BENCH isr entry counts min %d max %d; max after bench_ref %d, after foc_current %d\n", ent_min, ent_max,
                   st_ref, st_cur);
            for (uint16_t i = 0; i < bench_nf; i++)
                printf("SFRA %u %ld %ld %ld %ld %ld\n", bench_hz[i], (long)b_len[i], (long)b_rs[i],
                       (long)b_rc[i], (long)b_ys[i], (long)b_yc[i]);
            printf("STEP %d %d %d", BENCH_BIAS, BENCH_STEP, STEP_PRE);
            for (uint16_t i = 0; i < STEP_LEN; i++)
                printf(" %d", step_buf[i]);
            printf("\nBENCH END\n");
            demo_left = 10;                         /* demo resumes after 2 s */
        }
        jl_process(&jl);
        if (song_on && !song_tick(demo_on && state == ST_RUN))
            demo_left = 1;                          /* the song is over: the profile goes on */
        if ((int32_t)(cycles() - next) >= 0) {
            next += CORE_HZ / 5;
            /* The speed PI from the live inertia estimate: written while
             * running (the integral is kept in A, so the gains can change
             * without a jump in iq; both values stay below 2^15, so the
             * fast loop can't see half an update). */
            int32_t kp, ki;
            int valid = jl_gains(&jl, tuning.f_speed_hz, at.r, &kp, &ki);
            if (valid && adapt && state == ST_RUN) {
                foc.g.kp_speed = kp;
                foc.g.ki_speed = ki;
                foc.g.spd_zf = speed_zf(kp, ki);
                foc.g.spd_b = (int16_t)(at.b * 256 + 0.5f);
            }
            /* Start-up from the live model while stopped; a start counts
             * as good after 1 s on the speed loop, as failed at a stall
             * before that. */
            static uint16_t start_watch;
            if (state == ST_STOP && adapt)
                st_update(&su, &jl, &motor, &tuning, &gains);
            if (start_new) {
                start_new = 0;
                start_watch = 1;
            } else if (start_watch) {
                if (state == ST_RUN && foc.blend >= 2048) {
                    if (++start_watch > 5) {
                        st_result(&su, 1, &tuning);
                        start_watch = 0;
                    }
                } else if (state == ST_FAULT) {
                    if (faults & F_STALL) {
                        st_result(&su, 0, &tuning);
                        printf("start failed: ");
                        params_print_startup(&su, gains.merge_hz);
                    }
                    start_watch = 0;
                } else if (state == ST_STOP) {
                    start_watch = 0;
                }
            }
            /* HFI's error map: every other tick the fast loop's sums
             * (snapshot), the residual's harmonics integrated into hc. */
            static uint16_t hl_wait;
            if (!hl_wait) {
                foc.h_req = 1;
                hl_wait = 1;
            } else if (!foc.h_req) {
                hl_wait = 0;
                if (foc.csn >= 200) {                  /* of 400 a snapshot (1 kHz) */
                    /* the PI's cogging current, integrated into the
                     * feedforward (gain 0.5) */
                    cl_n += foc.csn;
                    for (uint16_t k = 0; k < 4; k++) {
                        int32_t c = foc.cf[k] + foc.cs[k] / (int32_t)foc.csn;
                        foc.cf[k] = (int16_t)(c > 2000 ? 2000 : c < -2000 ? -2000 : c);   /* 0.5 A */
                    }
                }
                if (foc.hsn >= 1000) {
                    hl_n += foc.hsn;
                    for (uint16_t k = 0; k < 4; k++) {
                        int32_t a = foc.hs[k] / (int32_t)foc.hsn;   /* half the coefficient */
                        int32_t c = foc.hc[k] + a;                 /* times 2 (coefficient), times 0.5 (gain) */
                        foc.hc[k] = (int16_t)(c > 6554 ? 6554 : c < -6554 ? -6554 : c);
                    }
                }
            }
            /* Ke from the observer's back-EMF at a steady speed well above
             * the switch-over (about 10 s average): only the inertia in
             * kg m^2 uses it, the control doesn't. */
            if (state == ST_RUN && mode == MODE_FOC_SENSORLESS && foc.blend >= 2048 && steady_ke(&foc, gains.merge_hz)) {
                float ke = (float)foc.ed * (float)FOC_U_SCALE / 32768 /
                           (2 * 3.14159265f * (float)foc.w_filt * (float)FOC_F_SCALE / 32768);
                motor.ke += 0.02f * ((ke < 0 ? -ke : ke) - motor.ke);
            }
            /* Autotuner probes: at a steady reference (0.8 s, the gains in
             * place), from 30 Hz (below, the observer has too little
             * back-EMF) to the 120 Hz request limit (stepping down near the
             * top, clear of the voltage limit), and in the demo with 2 s of
             * the segment left for the 1.5 s test; before the inertia is
             * known too (with the default gains), for the excitation the
             * estimate needs. A load step at the end
             * (tune_probe) scores the disturbance rejection, which the
             * integral gain is for. */
            static uint16_t steady;
            if (state == ST_RUN && mode == MODE_FOC_SENSORLESS && foc.blend >= 2048 && !spd_on &&
                !spd_done && foc.spd_ref == (int32_t)speed_req_hz << 16)
                steady++;
            else
                steady = 0;
            int16_t base = speed_req_hz, mag = base < 0 ? (int16_t)-base : base;
            if (adapt && at.state == AT_RUN && steady >= 4 && !slog_on && !slog_done && !song_on && mag >= 30 && mag <= 120 &&
                (!demo_on || demo_left >= 10)) {
                tune_probe(&spd, base, 120);
                spd_auto = 1;
                spd_on = 1;
                steady = 0;
            }
            /* Learned parameters to flash: while stopped, when something
             * new has been learned (inertia, autotune, cogging, HFI map),
             * or every 30 min if anything (flash wear). */
            if (st_age < 0xFFFF)
                st_age++;
            uint16_t mask = (jl.a_used ? 1 : 0) | (at.state == AT_DONE ? 2 : 0) | (cl_n >= 20000 ? 4 : 0) |
                            (hl_n >= 100000 ? 8 : 0);
            if (state == ST_STOP && !faults && !ident_req && !run_req && mask &&
                ((mask & ~st_mask) || st_age >= 9000)) {
                store_t s;
                s.motor = motor;
                s.rs0 = rs0 ? rs0 : motor.rs;
                for (uint16_t k = 0; k < 3; k++)
                    s.j_theta[k] = jl.theta[k];
                s.j_a = jl.a_used;
                s.at_r = at.state == AT_DONE ? at.cr : at.r;
                s.at_b = at.state == AT_DONE ? at.cb : at.b;
                s.at_done = at.state == AT_DONE;
                for (uint16_t k = 0; k < 4; k++) {
                    s.cf[k] = foc.cf[k];
                    s.hc[k] = foc.hc[k];
                }
                const char *se = store_save(&s);
                printf("flash: learned parameters %s%s\n", se ? "not saved: " : "saved", se ? se : "");
                st_mask |= mask;
                st_age = 0;
            }
            /* Rs probe: every 60 s at a steady 40-100 Hz (back-EMF, not
             * while another test runs). */
            static uint16_t rs_wait;
            if (rs_wait < 300)
                rs_wait++;
            if (adapt && rs_wait >= 300 && steady >= 4 && !spd_on && !spd_done && !rs_on && !rs_done &&
                !slog_on && !song_on && !foc.hfi && mag >= 40 && mag <= 100 && (!demo_on || demo_left >= 5)) {
                rsp_start(&rsp, IDENT_I1, IDENT_I2);
                rs_on = 1;
                rs_wait = 0;
                steady = 0;
            }
            if (demo_on) {
                if (state == ST_FAULT) {
                    if (++fault_wait >= 15) {           /* 3 s, then restart */
                        printf("demo: restarting after fault %x\n", faults);
                        DSC_REG16(PWMA_FSTS0) = PWM_FSTS0_FFULL0 | PWM_FSTS0_FFLAG0;
                        faults = 0;
                        state = ST_STOP;
                        fault_wait = 0;
                        demo_i = N_DEMO - 1;
                        demo_left = 1;
                    }
                } else if (--demo_left == 0) {
                    int16_t prev = speed_req_hz;
                    demo_i = (uint16_t)((demo_i + 1) % N_DEMO);
                    demo_left = demo[demo_i].ticks;
                    int16_t hz = demo[demo_i].hz;
                    if (hz == SONG) {
                        if (state == ST_RUN && foc.blend >= 2048 && !spd_on) {
                            printf("demo: Ode to Joy\n");
                            song_start();
                            demo_left = 0xFFFF;         /* until the song is over */
                        } else {
                            demo_left = 1;
                        }
                    } else if (hz == 0) {
                        stop();
                    } else {
                        if ((hz < 0) != (prev < 0) && state != ST_STOP)
                            stop();                     /* reverse only from standstill */
                        speed_req_hz = hz;
                        req_frac = 0;
                        if (state == ST_STOP) {
                            mode = MODE_FOC_SENSORLESS;
                            request_run();
                        }
                    }
                }
            }
            if ((state == ST_RUN || state == ST_ALIGN || state == ST_FAULT) && !song_on)
                status();                           /* not in the song: its timing */
        }
    }
}
