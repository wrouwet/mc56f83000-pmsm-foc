/* Field-oriented control in fixed point (Q15 of the scales below). */
#ifndef FOC_H
#define FOC_H
#include <stdint.h>
#include "dsp.h"                    /* the toolchain's libs/core */
#include "motor_params.h"

/* Scales: Q15 1.0 = */
#define FOC_I_SCALE     8.25            /* A (ADC full scale of the power stage) */
#define FOC_U_SCALE     35.1029         /* V = 60.8 V / sqrt(3) */
#define FOC_F_SCALE     400.0           /* Hz electrical */
#define FOC_TS          0.0001          /* fast loop: 10 kHz */
#define FOC_ALIGN_TICKS 3000            /* 0.3 s */
#define FOC_RAMP_HZ_PER_S 80            /* start-up ramp and speed reference ramp */

/* FOC_BENCH: current loops only, angle 0, references set by the caller
 * (frequency response and step tests at standstill, d axis). */
enum foc_kind { FOC_SCALAR, FOC_OPENLOOP, FOC_SENSORLESS, FOC_BENCH };

typedef struct {
    int32_t integ;                      /* Q30 */
    int16_t kp, ki;                     /* Q15 (ki per tick) */
} pi_t;

typedef struct {
    uint16_t kind;
    foc_gains_t g;                      /* from foc_gains_compute, copied by foc_init */
    int16_t speed_req_hz;               /* input: electrical Hz */
    uint16_t speed_req_frac;            /* input: its fraction, 1/65536 Hz (the demo's song) */
    int16_t udc;                        /* input: DC-bus ADC result (0..32760) */
    /* angle and frequency of the open-loop ramp */
    uint32_t th_ol;                     /* 32-bit electrical angle */
    int32_t f_ol;                       /* Hz << 16 */
    /* current loops (pid, piq: the C ones the observer's PIs share the
     * type of; cpd, cpq: the library PIs the fast path uses) */
    pi_t pid, piq;
    dsp_pi_t cpd, cpq;
    int16_t id_ref, iq_ref;
    int16_t id, iq, ud, uq;
    /* observer: estimated frame angle, speed (Q15 of FOC_F_SCALE) */
    uint32_t th_est;
    int16_t w_est;
    int32_t w_integ;                    /* tracking observer integrator, Q30 */
    int16_t ig_hat, id_hat;             /* estimated currents (gamma, delta) */
    pi_t peg, ped;                      /* BEMF estimators */
    int16_t eg, ed;                     /* estimated BEMF (Q15 of U scale) */
    int16_t w_filt;
    uint16_t sensorless;                /* observer angle in use */
    int16_t th_err;                     /* observer angle error, Q15 of 1 rad */
    uint16_t locked;                    /* ticks with a small angle error */
    uint16_t blend;                     /* open-loop to observer angle, 0..2048 */
    int16_t th_off;                     /* ramp angle - observer angle at the switch */
    uint16_t stall_ticks;
    /* recomputed at 1 kHz (they change slowly) */
    uint16_t slow;
    int32_t kdc;                        /* 2^27 / Udc (Q12: U_SCALE / (Udc / sqrt 3)) */
    int32_t inv_bemf;                   /* 2^24 / |e_delta|, 0 below the threshold */
    int16_t limq;                       /* q-axis voltage limit */
    uint16_t stalled;                   /* output: the rotor isn't following */
    /* high-frequency injection: a +-hf_u square wave at half the PWM rate
     * on the estimated d axis; the current loops see the mean of two
     * samples, the tracking observer the angle error from the change */
    uint16_t hfi;                       /* injection and HFI tracking on */
    int16_t hf_sgn;                     /* this tick's injection: + (1) or - (0) */
    int16_t hd_prev, hq_prev;           /* last sample's currents, estimated frame */
    int16_t hd, hq;                     /* their change over the period */
    int16_t hf_amp;                     /* |hd| low-passed */
    int32_t hf_inv;                     /* 2^24 / hf_amp (slow), 0 if too small */
    int32_t pol_p, pol_m;               /* start: sum |hd| at +i_pol, at -i_pol */
    /* HFI's error against the rotor's position (the saliency changes with
     * it): hc, cos / sin of 2 and 4 theta (Q15 of 1 rad), subtracted
     * from its angle error; learned by the main loop from ha, the
     * difference to the back-EMF observer's error times cos / sin n theta,
     * summed while both see the rotor (hn samples; h_learn). h_req: the
     * main loop asks for the sums (snapshot hs, hsn; ha cleared). */
    int16_t hc[4];
    int16_t tr[4];                      /* this sample's cos / sin 2, 4 theta */
    int32_t ha[4], hs[4];
    uint16_t hn, hsn;
    uint16_t h_learn;
    volatile uint16_t h_req;
    uint16_t hf_mix;                    /* leaving HFI: 0 .. 256, the back-EMF's share */
    /* I/f at very low speed: iff 1 on (the current i_if on the d axis of
     * the open-loop angle th_ol, f_ol = spd_ref; HFI, injected on that
     * axis, measures the rotor's lag behind it), 2 leaving (50 ms);
     * if_t the 50 ms ramp in and out, if_iq0 the q current when it
     * started, if_d0 the d current left when it ended. */
    uint16_t iff, if_t;
    int16_t if_amp0;                    /* HFI's ripple when I/f started (no d current) */
    uint16_t if_flips;                  /* I/f polarity corrections (diagnostic) */
    int16_t if_iq0, if_d0;
    /* Cogging: cf, the q current for cos / sin 6 and 12 theta (Q15 of
     * FOC_I_SCALE), added to the speed loop's output (fading out by
     * 10 Hz); learned by the main loop from ca, the speed PI's output
     * times cos / sin n theta, summed at a crawl (0.5 .. 2.5 Hz, the
     * speed loop much faster than the cogging; cn samples, c_learn),
     * snapshot cs, csn with the HFI map's (h_req). */
    int16_t cf[4];
    int32_t ca[4], cs[4];
    uint16_t cn, csn;
    uint16_t c_learn;
    /* speed loop */
    pi_t pis;
    uint16_t tick, phase_ticks;
    int32_t spd_ref;                    /* speed loop reference, Hz << 16, ramped to the request */
    int32_t spd_flt;                    /* spd_ref through the prefilter, Hz << 16 */
    int16_t wr[32];                     /* the speed estimate at 1 kHz, for the average */
    uint16_t wr_i;                      /* over the cogging period below 30 Hz */
    int16_t iq_dist;                    /* added to the speed loop's output, unseen by
                                         * it: a load step for the autotuner */
    int16_t speed_hz;                   /* output: estimated / ramp speed */
    int16_t ualpha, ubeta;
    /* set by foc_update for the next foc_current */
    int16_t lim;                        /* voltage limit, 0.9 Udc / sqrt 3 */
    int16_t s, c;                       /* sin, cos of the angle predicted for the next sample */
    /* kept from foc_current for foc_update */
    int16_t ial, ibe;                   /* alpha-beta currents of this sample */
    int16_t ua_prev, ub_prev;           /* voltage applied over the period just ended */
} foc_t;

void foc_init(foc_t *f, uint16_t kind, const foc_gains_t *g);
/* The fast loop in two halves: foc_current right after the ADC (Clarke, Park
 * with the predicted angle, the current PIs, inverse Park, SVM: the duties
 * for the PWM), foc_update after the PWM is written (observer, angle and
 * speed, the slow quantities, the angle for the next sample). */
void foc_current(foc_t *f, int16_t ia, int16_t ib, int16_t ic, int16_t duty[3]);
void foc_update(foc_t *f);
int16_t foc_sin(uint16_t th);
int16_t foc_cos(uint16_t th);
void foc_svm(int16_t ualpha, int16_t ubeta, int32_t kdc, int16_t duty[3]);
#endif
