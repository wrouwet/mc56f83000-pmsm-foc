# Runtime motor parameters and start-up identification (design sketch)

Status: steps 1 and 3 of the integration plan (section 6) are built and
tested on the board: `src/motor_params.[ch]`, `src/ident.[ch]`,
`src/params_cmd.[ch]`, commands `i` and `p` (see the README). Differences
from the sketch below: the voltage step holds the d PI's output (gains
zeroed, integrator set) instead of an `open_ud` flag in `foc_current`; it
starts from the 0.5 A bias, so the rotor stays held; tau comes from the
20 % and 80 % crossings; the fast loop does integer work only. Steps 2
(set commands), 4 (flash) and 5 are not done.

## 1. Where things stand

All motor data and gains are compile-time `#define`s:

| Item | Where | Used for |
|---|---|---|
| `RS`, `LD`, `LQ` | `src/foc.c` | current-loop gains, observer model |
| `WC`, `WO`, `WT` | `src/foc.c` | loop bandwidths (288 / 300 / 70 Hz) |
| `KP_D`..`KI_T`, `G_D`, `G_Q`, `R_S`, `WL_D`, `WL_Q` | `src/foc.c` | derived Q15 gains |
| `I_START`, `MERGE_HZ`, `IQ_MAX`, `IQ_REGEN`, `KP_SPEED`, `KI_SPEED` | `src/foc.c` | start-up, speed loop |
| `FOC_I_SCALE`, `FOC_U_SCALE`, `FOC_F_SCALE`, `FOC_TS` | `src/foc.h` | power-stage scaling |
| `POLE_PAIRS`, `RS_OHM`, `LD_H`, `LQ_H`, `KE_VS` | `src/main.c` | duplicates, mostly unused |
| trip limits | `src/main.c` | protection |

Consequences: one motor per build, no field tuning, and the same numbers
are in two files.

## 2. Goals

1. One struct holds everything that is specific to a motor.
2. The Q15 gains are computed from that struct once, at start-up (or when
   the parameters change), not by the preprocessor.
3. Optional identification of Rs, Ld (and Lq, Ke) at start-up, filling the
   same struct.
4. No new cost in the 10 kHz loop: the fast path keeps reading the same
   gain fields in `foc_t`.

Non-goals for this step: online adaptation, temperature tracking, field
weakening, MTPA.

## 3. Proposed data structures

Split the data in three, so each can come from a different source (flash
defaults, identification, a debug link):

```c
/* src/motor_params.h */
#ifndef MOTOR_PARAMS_H
#define MOTOR_PARAMS_H
#include <stdint.h>

/* Physical motor data, SI units. Source: datasheet, identification, or
 * flash. */
typedef struct {
    float rs;               /* ohm, phase (not line-line) */
    float ld, lq;           /* H */
    float ke;               /* V s / rad, electrical, phase peak */
    uint16_t pole_pairs;
    float i_rated;          /* A peak */
    float i_max;            /* A peak, software trip */
} motor_t;

/* Design choices for the controllers. Same motor, different tuning. */
typedef struct {
    float f_current_hz;     /* current loops, zeta = 1 */
    float f_observer_hz;    /* back-EMF observer PIs */
    float f_track_hz;       /* tracking observer (PLL) */
    float i_align, i_start; /* A */
    float merge_hz;         /* handover to the observer, electrical Hz */
    float iq_max, iq_regen; /* A, motoring / braking limits */
    float kp_speed;         /* A per electrical Hz */
    float ki_speed;         /* A per electrical Hz per ms */
} tuning_t;

/* Fixed-point values the fast loop and the observer use. Everything the
 * #define block of foc.c computes today. */
typedef struct {
    int16_t kp_d, ki_d, kp_q, ki_q;
    int16_t kp_od, ki_od, kp_oq, ki_oq;
    int16_t g_d, g_q;           /* Q12 */
    int16_t r_s, wl_d, wl_q;
    int16_t kp_t, ki_t;
    int16_t i_align, i_start, iq_max, iq_regen;
    int32_t kp_speed, ki_speed;
    uint16_t merge_hz;
} foc_gains_t;

/* Convert physical data and tuning into fixed-point gains. */
void foc_gains_compute(foc_gains_t *g, const motor_t *m, const tuning_t *t);

/* Defaults for the Linix 45ZWN24-40. */
extern const motor_t   MOTOR_LINIX_45ZWN24_40;
extern const tuning_t  TUNING_DEFAULT;
#endif
```

`foc_t` gets a `foc_gains_t gains;` member (or a pointer to one).
`foc_init(foc_t *f, uint16_t kind, const foc_gains_t *g)` copies it and
calls `pi_init` / sets `cpd`, `cpq` from `g` rather than from macros. In
`observer()` and `foc_update()` every macro (`WL_Q`, `G_D`, `KP_T`, `I_START`
...) becomes `f->gains.<field>`.

## 4. Computing the gains at run time

The macros use `double` expressions, which the compiler folds. At run time
the same math in `float` is emulated in software on this DSC, which costs
code size (the build is about 7.6 K words) and some thousands of cycles,
but it runs once, outside the fast loop. If code size matters, do the
computation in 32-bit integer arithmetic with scaled constants, or compute
on the host and send the result over the UART.

```c
/* src/motor_params.c (prototype) */
#include "motor_params.h"
#include "foc.h"

#define PI_F 3.14159265f

static int16_t q15(float x)
{
    float v = x * 32768.0f + (x < 0 ? -0.5f : 0.5f);
    return v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : (int16_t)v;
}

void foc_gains_compute(foc_gains_t *g, const motor_t *m, const tuning_t *t)
{
    const float ki2u = FOC_I_SCALE / FOC_U_SCALE;
    const float w_s  = 2 * PI_F * FOC_F_SCALE;
    const float wc = 2 * PI_F * t->f_current_hz;
    const float wo = 2 * PI_F * t->f_observer_hz;
    const float wt = 2 * PI_F * t->f_track_hz;

    g->kp_d = q15((2 * wc * m->ld - m->rs) * ki2u);
    g->ki_d = q15(wc * wc * m->ld * FOC_TS * ki2u);
    g->kp_q = q15((2 * wc * m->lq - m->rs) * ki2u);
    g->ki_q = q15(wc * wc * m->lq * FOC_TS * ki2u);

    g->kp_od = q15(2 * wo * m->ld * ki2u);
    g->ki_od = q15(wo * wo * m->ld * FOC_TS * ki2u);
    g->kp_oq = q15(2 * wo * m->lq * ki2u);
    g->ki_oq = q15(wo * wo * m->lq * FOC_TS * ki2u);
    g->g_d = (int16_t)(FOC_TS / m->ld / ki2u * 4096.0f + 0.5f);
    g->g_q = (int16_t)(FOC_TS / m->lq / ki2u * 4096.0f + 0.5f);
    g->r_s  = q15(m->rs * ki2u);
    g->wl_d = q15(w_s * m->ld * ki2u);
    g->wl_q = q15(w_s * m->lq * ki2u);

    g->kp_t = q15(2 * wt / w_s);
    g->ki_t = q15(wt * wt * FOC_TS / w_s);

    g->i_align  = q15(t->i_align  / FOC_I_SCALE);
    g->i_start  = q15(t->i_start  / FOC_I_SCALE);
    g->iq_max   = q15(t->iq_max   / FOC_I_SCALE);
    g->iq_regen = q15(t->iq_regen / FOC_I_SCALE);
    g->kp_speed = (int32_t)(t->kp_speed / FOC_I_SCALE * 32768.0f);
    g->ki_speed = (int32_t)(t->ki_speed / FOC_I_SCALE * 32768.0f * 256.0f);
    g->merge_hz = (uint16_t)t->merge_hz;
}
```

Checks to add before use (reject, do not clamp silently):
- `kp_d` and `kp_q` must not be negative: `2 * wc * L > Rs` fails for a
  very large Rs or a very low bandwidth.
- Every Q15 value must be inside range (the `q15` saturation hides it).
- The observer needs `f_observer_hz` well below the PWM rate and
  `f_track_hz` below `f_observer_hz`.
- Keep the existing 1 / `TH_PER_W` constant (`TH_PER_W 5243`) tied to
  `FOC_F_SCALE` and `FOC_TS`; it is not a motor parameter.

## 5. Start-up identification

Run once, in a new state `ST_IDENT` between `ST_CALIB` (offsets measured
with the outputs off, as today) and `ST_ALIGN`. The rotor is held on the d
axis, so only d-axis quantities are measured.

### 5.1 Rs: two-level DC test

1. Align the rotor: ramp `id_ref` to `I_ALIGN` as in the existing align
   phase and wait for the current to settle.
2. Hold two d-axis currents, `I1` and `I2` (for example 0.5 A and 1.0 A),
   each for about 100 ms, with the current PI running.
3. At each level average `ud` (the PI output) and `id` over the last 50 ms.
4. `Rs = (ud2 - ud1) / (id2 - id1)`.

The difference of two levels cancels the inverter's dead-time and switch
voltage drop, which is nearly constant with current. A single-level
`ud / id` would be too high. Keep currents small so the winding does not
heat during the test, and note that Rs found this way is at the current
winding temperature.

### 5.2 Ld: voltage step

1. With the rotor aligned and `id` near zero, apply a d-axis voltage step
   open-loop (bypass the d PI: set `ud` directly) of `U` volts.
2. Log `id` per tick (10 kHz gives 100 us resolution).
3. The current follows `id(t) = (U / Rs) (1 - exp(-t Rs / Ld))`. Find the
   time `t63` at which `id` reaches 63 % of the final value, then
   `Ld = Rs * t63`. (Use Rs from 5.1 and a step small enough to avoid
   saturation: the step should stop before the current reaches the
   software trip.)
4. Alternative: fit the initial slope, `Ld = U / (did/dt)`, taken over the
   first few ticks. Quicker but noisier.

### 5.3 Lq

The d-axis test cannot measure Lq. Options, in order of effort:
- Assume `Lq = Ld * ratio`, with the ratio from the datasheet or from the
  default motor (here 0.512 / 0.403, about 1.27). Simplest.
- Repeat 5.2 with the rotor mechanically locked and the current vector 90
  electrical degrees from the d axis.
- High-frequency injection while running at low speed. Most work.

### 5.4 Ke

Measured while the motor runs in sensorless mode, not at standstill:
`Ke = e_delta / w_el` where `e_delta` is `foc.ed` (the observer's back-EMF
estimate, in volts after `FOC_U_SCALE`) and `w_el = 2 pi f_el`. Average over
a second at a steady speed above `merge_hz`. The result is only needed for
diagnostics and for anything that later uses Ke (field weakening, a
back-EMF threshold); the observer here does not need it.

### 5.5 Prototype of the Rs and L state machine

Runs in the 10 kHz ISR, called from the `ST_IDENT` case. All fields are in
the `foc_t` or a small `ident_t`. Voltages and currents are Q15 of
`FOC_U_SCALE` and `FOC_I_SCALE`.

```c
/* src/ident.c (prototype) */
#include <stdint.h>
#include "foc.h"

enum ident_step { ID_ALIGN, ID_RS1, ID_RS2, ID_L_STEP, ID_DONE, ID_FAIL };

typedef struct {
    uint16_t step;
    uint16_t tick;
    int32_t sum_u, sum_i;           /* averages over the settled window */
    int16_t u1, i1, u2, i2;         /* the two Rs operating points */
    int16_t i_log[64];              /* d current after the voltage step */
    float rs, ld;
} ident_t;

#define T_ALIGN   5000              /* 0.5 s */
#define T_RS      1500              /* 150 ms per level */
#define T_RS_AVG  500               /* average the last 50 ms */
#define N_LOG     64                /* 6.4 ms of the step response */

/* Returns 1 when done (success: id->rs, id->ld valid), -1 on failure, 0 else.
 * Runs after foc_current has used foc.id_ref / foc.ud this tick. */
int ident_step(ident_t *s, foc_t *f, float i1_a, float i2_a, float u_step_v)
{
    switch (s->step) {
    case ID_ALIGN:
        f->iq_ref = 0;
        f->id_ref = (int16_t)(((int32_t)(i1_a / FOC_I_SCALE * 32768.0f)
                               * s->tick) / T_ALIGN);
        if (++s->tick >= T_ALIGN) {
            s->tick = 0;
            s->sum_u = s->sum_i = 0;
            s->step = ID_RS1;
        }
        break;

    case ID_RS1:
    case ID_RS2: {
        float ia = s->step == ID_RS1 ? i1_a : i2_a;
        f->id_ref = (int16_t)(ia / FOC_I_SCALE * 32768.0f);
        if (s->tick >= T_RS - T_RS_AVG) {
            s->sum_u += f->ud;
            s->sum_i += f->id;
        }
        if (++s->tick >= T_RS) {
            int16_t u = (int16_t)(s->sum_u / T_RS_AVG);
            int16_t i = (int16_t)(s->sum_i / T_RS_AVG);
            s->tick = 0;
            s->sum_u = s->sum_i = 0;
            if (s->step == ID_RS1) {
                s->u1 = u; s->i1 = i; s->step = ID_RS2;
            } else {
                s->u2 = u; s->i2 = i;
                int32_t du = s->u2 - s->u1, di = s->i2 - s->i1;
                if (di < 64)                        /* too small a difference */
                    return -1;
                /* ohm = (du * U_SCALE) / (di * I_SCALE) */
                s->rs = ((float)du * FOC_U_SCALE) / ((float)di * FOC_I_SCALE);
                /* Drop to a low current, then do the voltage step. */
                f->id_ref = 0;
                s->step = ID_L_STEP;
                s->tick = 0;
            }
        }
        break;
    }

    case ID_L_STEP:
        /* Wait 100 ms for the current to reach zero, then apply the step
         * with the d PI bypassed: foc_current would overwrite f->ud, so a
         * flag (e.g. f->open_ud) is needed in foc_current to skip the PI
         * and use f->ud as given. */
        if (s->tick < 1000) {
            f->open_ud = 0;
        } else {
            f->open_ud = 1;
            f->ud = (int16_t)(u_step_v / FOC_U_SCALE * 32768.0f);
            uint16_t k = s->tick - 1000;
            if (k < N_LOG)
                s->i_log[k] = f->id;
            if (k >= N_LOG) {
                /* Final value from the steady-state: U / Rs. */
                float i_final = u_step_v / s->rs;                /* A */
                float i_63    = 0.632f * i_final / FOC_I_SCALE * 32768.0f;
                uint16_t t63 = 0;
                while (t63 < N_LOG && s->i_log[t63] < (int16_t)i_63)
                    t63++;
                if (t63 == 0 || t63 >= N_LOG)
                    return -1;          /* the step was too small or too big */
                s->ld = s->rs * (t63 * FOC_TS);        /* Ld = Rs * tau */
                f->open_ud = 0;
                f->id_ref = 0;
                s->step = ID_DONE;
                return 1;
            }
        }
        s->tick++;
        break;
    }
    return 0;
}
```

Notes on the prototype:
- The 64-sample window must contain the 63 % point: with Ld 0.4 mH and Rs
  0.55 ohm, `tau` is about 0.7 ms (7 ticks), so 6.4 ms is a lot more than
  needed. Lower `N_LOG` to 32 to save RAM, or keep it to check the curve
  has settled.
- `i_final = U / Rs` assumes the rotor stays put and the current does not
  reach the trip. For `U` = 2 V, `i_final` is about 3.6 A: too large. Use a
  voltage step that gives 0.5 to 1 A at the end (`U = 0.3` to `0.5 V`), or
  stop the step early and extrapolate. That choice needs bench trials.
- The rotor can twitch on the step: the aligned bias current from the Rs
  step (or a small d offset) keeps it on the d axis.
- A fault (`F_OVERCURRENT`, `F_UNDERVOLT`) during identification must abort
  it and leave the defaults in place.

### 5.6 Acceptance of the result

Before the identified values replace the defaults, check they are sane:
- `0.5 * default < Rs < 2 * default`, same for Ld (set the window from the
  motor class, not from this motor).
- If out of range: print a message on the UART, keep the defaults, set a
  non-fatal `ident_failed` flag.

## 6. Integration plan

1. **Refactor only**, no behaviour change:
   - add `motor_params.[ch]`, move the numbers from `foc.c` and `main.c`
     there, compute the gains in `foc_gains_compute`;
   - replace the macros in `foc.c` with `f->gains.*`;
   - check that the computed gains equal the old macro values, by printing
     both in a debug build (any difference above 1 LSB is a bug);
   - run the benchmark (`b`) and the demo: the numbers in the README
     (490 Hz bandwidth, 81 degrees margin, 3070-3260 cycles) must not change
     noticeably. The ISR cost may grow slightly from reading gains through
     a pointer or struct member.
2. **UART commands** for the parameters (`p` print, `R`/`L`/`Q` set Rs,
   Ld, Lq): the main loop already parses single characters. Recompute the
   gains only when stopped.
3. **Identification state** (`ST_IDENT`, command `i`): add `ident.c`,
   the `open_ud` flag in `foc_current`, and the sanity check in 5.6. Run it
   at standstill only.
4. **Persist** the identified values in flash if the part has free
   sectors; otherwise, run identification at each start.
5. **Optional later**: a Ke estimate (5.4), a temperature-dependent
   Rs correction, a table of motors selected by a build flag or a command.

## 7. Risks and open questions

- **Code size and RAM**: software float adds code. Measure with `make`.
  Fallback: integer math or host-side computation.
- **Fast loop timing**: the fast loop is about a third of the CPU. Reading
  gains from `f->gains` instead of immediates should be cheap, but check
  `isr_cycles_max` after the change.
- **Safety**: identification drives current into a motor that may not be
  the one the defaults were set for. Keep the currents low, keep the
  hardware comparator trip active, and abort on any fault.
- **Rotor movement**: align with enough current to hold the rotor, and
  make sure the shaft is free to settle.
- **Accuracy**: dead time and ADC offsets limit the Rs result at low
  current. The two-level method reduces it but does not remove it.
- **Lq and saliency**: with a d-axis-only test, Lq is an assumption.
  Say so clearly in the UART report.
- **Who sets the tuning**: the bandwidths here are the repo's current
  choices; a different motor may need different `tuning_t`, in particular
  with a supply that has current limiting (README: the current loops are
  tuned for a supply without current limit).

## 8. Suggested first task

Do only step 1 of the integration plan. It touches `foc.c`, `foc.h` and
`main.c`, adds two files, and can be verified without changing the
hardware setup. Steps 2 and 3 are separate pieces of work.
