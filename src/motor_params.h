/* Motor data, controller tuning and the fixed-point gains computed from
 * them at run time (docs/motor-params-design.md). */
#ifndef MOTOR_PARAMS_H
#define MOTOR_PARAMS_H
#include <stdint.h>

/* Physical motor data, SI units: datasheet, identification (ident.c). */
typedef struct {
    float rs;                   /* ohm, phase */
    float ld, lq;               /* H */
    float ke;                   /* V s / rad, electrical, phase peak */
    uint16_t pole_pairs;
} motor_t;

/* Design choices for the controllers: the same motor, different tuning. */
typedef struct {
    float f_current_hz;         /* current loops, zeta = 1 */
    float f_observer_hz;        /* back-EMF observer PIs */
    float f_track_hz;           /* tracking observer (angle to speed) */
    float i_align, i_start;     /* A */
    float e_merge;              /* V (phase peak): the back-EMF at the handover
                                 * to the observer, merge_hz = e_merge / (2 pi Ke) */
    float iq_max, iq_regen;     /* A, motoring / braking limits */
    float kp_speed;             /* A per electrical Hz */
    float ki_speed;             /* A per electrical Hz per ms */
    float f_speed_hz;           /* speed loop bandwidth once the live inertia
                                 * estimate replaces kp_speed, ki_speed
                                 * (inertia.c): kp = 2 ws a */
    float ki_ratio;             /* ki relative to zeta = 1 (ws^2 a); the
                                 * autotuner's start (autotune.h) */
    float sp_weight;            /* speed reference weight on the proportional
                                 * term, 0..1 (1: plain PI); also tuned */
    float os_max;               /* %, the autotuner's overshoot limit */
    float u_hfi;                /* V, high-frequency injection amplitude */
    float hfi_hz;               /* HFI below 0.75 of this, the back-EMF observer
                                 * above 1.25 (electrical Hz); 0: open-loop start */
    float i_pol;                /* A, the polarity test's d current pulses */
    float if_hz;                /* open-loop current-frequency drive (I/f) up to this
                                 * request, back to closed loop above 1.5 times;
                                 * 0: none (needs HFI) */
    float i_if;                 /* A, its current */
} tuning_t;

/* The fixed-point values the fast loop and the observer use (Q15 of the
 * scales in foc.h unless noted). */
typedef struct {
    int16_t kp_d, ki_d, kp_q, ki_q;         /* current PIs */
    int16_t kp_od, ki_od, kp_oq, ki_oq;     /* observer PIs */
    int16_t g_d, g_q;                       /* Q12 */
    int16_t r_s, wl_d, wl_q;
    int16_t kp_t, ki_t;                     /* tracking observer */
    int16_t i_align, i_start, iq_max, iq_regen;
    int32_t kp_speed, ki_speed;             /* iq per Hz; per Hz per ms in 1/256 */
    int16_t spd_zf;                         /* reference prefilter per ms (speed_zf) */
    int16_t spd_b;                          /* sp_weight, Q8 */
    int16_t merge_hz;
    int16_t hf_u;                           /* injection amplitude */
    int16_t hf_k;                           /* Q12: (Lq + Ld) / (2 (Lq - Ld)), angle per
                                             * cross / along current change */
    int16_t hf_on_hz, hf_off_hz;            /* 0: no HFI start (open-loop ramp) */
    int16_t i_pol;
    int32_t if_on, if_off;                  /* I/f: |spd_ref| (Hz << 16) limits, 0: none */
    int16_t i_if;
} foc_gains_t;

/* Fills g from m and t. Returns 0, or a message naming the first value
 * that is out of range (g is then not to be used). */
const char *foc_gains_compute(foc_gains_t *g, const motor_t *m, const tuning_t *t);

/* The switch-over speed (electrical Hz) for the back-EMF e_merge, within
 * MERGE_MIN_HZ .. MERGE_MAX_HZ. */
#define MERGE_MIN_HZ    15.0f
#define MERGE_MAX_HZ    60.0f
float merge_hz(const motor_t *m, const tuning_t *t);

/* The speed reference prefilter coefficient (Q15, per 1 ms tick) for the
 * speed PI kp, ki: a low-pass at the PI's zero, ki / kp. */
int16_t speed_zf(int32_t kp, int32_t ki);

extern const motor_t MOTOR_LINIX_45ZWN24_40;
extern const tuning_t TUNING_DEFAULT;
#endif
