/* Inertia: a live estimate that sets the speed-loop gains while the
 * motor runs, and a speed step test (command w) to measure the speed
 * loop and cross-check the estimate. */
#ifndef INERTIA_H
#define INERTIA_H
#include <stdint.h>
#include "foc.h"

/* ---- Live estimate ----
 * The fast loop pushes the speed estimate and the q current reference once
 * per speed-loop tick (1 kHz) while running sensorless; the main loop fits
 *   iq = a df/dt + c sgn(f) + b f
 * by recursive least squares on signals through the same second-order
 * low-pass L = 1 / (tau s + 1)^2; df/dt from the filter, s L f, not from
 * a difference of the speed, whose estimate carries ripple at 3 and 6
 * times the electrical frequency (s L keeps it small); strong
 * accelerations only (jl_process). a = 2 pi J / (pp Kt) the
 * current per acceleration. From a it sets the speed PI (jl_gains). */
#define JL_RING         64          /* 64 ms: the main loop's longest print */
#define JL_MIN_EXCITED  200         /* excited samples before the gains follow */

typedef struct {
    /* written by the fast loop */
    volatile uint16_t head;
    int16_t w[JL_RING], iq[JL_RING];
    uint16_t stamp[JL_RING];
    /* main loop */
    uint16_t tail, last_stamp, settle;
    int16_t iq_hist[4];             /* iq delayed to line up with the speed filter */
    float lp1[3], lp2[3];           /* the two filter stages: f, iq, sgn f */
    float theta[3];                 /* a (A per kHz/s), c (A), b (A per 100 Hz) */
    float p[3][3];
    uint32_t updates, excited;
    uint16_t overflows;             /* the main loop fell behind (samples lost) */
    float a_used;                   /* applied, smoothed; 0 until valid */
} jlive_t;

void jl_init(jlive_t *j);
/* Fast loop, after foc_update while running (stamp: a counter of fast
 * ticks, to detect gaps). */
void jl_push(jlive_t *j, const foc_t *f, uint16_t stamp);
/* Main loop: process the queued samples. */
void jl_process(jlive_t *j);
/* Main loop, every 200 ms: when the estimate is valid, the speed PI gains
 * from it, kp = 2 ws a, ki = ki_ratio ws^2 a for ws = 2 pi f_hz (returns 1
 * and sets kp, ki in the foc_gains_t units). */
int jl_gains(jlive_t *j, float f_hz, float ki_ratio, int32_t *kp, int32_t *ki);
/* The current (A) the fitted model expects at f_hz (> 0) while accelerating
 * at df_hz_s: friction, load and acceleration; 0 if not valid yet. */
float jl_load(const jlive_t *j, float f_hz, float df_hz_s);
/* kg m^2 from a (0 if not valid yet). */
float jl_inertia(const jlive_t *j, const motor_t *m);

/* ---- Speed step test ----
 * s0 -> s1 -> s0 without the reference ramp, speed and q current reference
 * logged at 1 kHz; J from the steps: J = pp Kt Int (iq - iq_f) dt / delta
 * w_el, iq_f the friction current (a line through the steady states). */
#define SPD_PRE         100         /* ms at s0 before the step up */
#define SPD_HOLD        700         /* ms at s1 */
#define SPD_N           1500        /* ms logged in all */
#define SPD_DIST        1100        /* ms: the load step, if any, from here to the end */

typedef struct {
    uint16_t idx;
    int16_t s0, s1;                 /* electrical Hz */
    int16_t dist;                   /* load step (iq, Q15 of FOC_I_SCALE), 0: none */
    int16_t w[SPD_N];               /* speed estimate (Q15 of FOC_F_SCALE) */
    int16_t iq[SPD_N];              /* q current reference (Q15 of FOC_I_SCALE) */
} spdtest_t;

typedef struct {
    float j_up, j_down, j;          /* kg m^2 */
} inertia_result_t;

void spdtest_start(spdtest_t *s, int16_t s0, int16_t s1);
/* Fast loop, after foc_update while running sensorless: logs and steps
 * the reference (speed_req: the request foc_update reads). 1 when done. */
int spdtest_tick(spdtest_t *s, foc_t *f, volatile int16_t *speed_req);
/* Main loop: J from the log. 0, or what went wrong. */
const char *inertia_estimate(const spdtest_t *s, const motor_t *m, inertia_result_t *r);
#endif
