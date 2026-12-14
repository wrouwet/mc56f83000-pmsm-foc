/* Field-oriented control of a PMSM in fixed point: Clarke/Park, d-q
 * current PI loops, space-vector modulation, an open-loop start-up ramp,
 * a back-EMF observer in the estimated d-q (gamma-delta) frame with a
 * tracking observer for angle and speed, and a speed PI loop.
 * Motor: Linix 45ZWN24-40 (parameters below), 10 kHz fast loop. */
#include "foc.h"

/* Motor */
#define RS      0.55                    /* ohm */
#define LD      0.000403                /* H */
#define LQ      0.000512                /* H */
#define PI_F    3.14159265358979

#define KI2U    (FOC_I_SCALE / FOC_U_SCALE)
#define W_S     (2 * PI_F * FOC_F_SCALE)
#define Q15F(x) ((int16_t)((x) * 32768.0 + 0.5))
#define AMPS(a) Q15F((a) / FOC_I_SCALE)
#define VOLTS(v) Q15F((v) / FOC_U_SCALE)

/* Current loops: zeta = 1, 288 Hz. */
#define WC      (2 * PI_F * 288)
#define KP_D    Q15F((2 * WC * LD - RS) * KI2U)
#define KI_D    Q15F(WC * WC * LD * FOC_TS * KI2U)
#define KP_Q    Q15F((2 * WC * LQ - RS) * KI2U)
#define KI_Q    Q15F(WC * WC * LQ * FOC_TS * KI2U)
/* BEMF observer: current model error PI, zeta = 1, 300 Hz. */
#define WO      (2 * PI_F * 300)
#define KP_OD   Q15F(2 * WO * LD * KI2U)
#define KI_OD   Q15F(WO * WO * LD * FOC_TS * KI2U)
#define KP_OQ   Q15F(2 * WO * LQ * KI2U)
#define KI_OQ   Q15F(WO * WO * LQ * FOC_TS * KI2U)
#define G_D     ((int16_t)(FOC_TS / LD / KI2U * 4096 + 0.5))     /* Q12 */
#define G_Q     ((int16_t)(FOC_TS / LQ / KI2U * 4096 + 0.5))
#define R_S     Q15F(RS * KI2U)
#define WL_D    Q15F(W_S * LD * KI2U)
#define WL_Q    Q15F(W_S * LQ * KI2U)
/* Tracking observer: angle error (Q15 of 1 rad) to speed, 70 Hz. */
#define WT      (2 * PI_F * 70)
#define KP_T    Q15F(2 * WT / W_S)
#define KI_T    Q15F(WT * WT * FOC_TS / W_S)
#define TH_PER_W 5243                   /* FOC_F_SCALE * Ts * 2^32 / 2^15 */

/* Start-up and speed loop */
#define I_ALIGN         AMPS(1.0)
#define I_START         AMPS(1.2)
#define MERGE_HZ        40
#define RAMP_HZ_PER_S   80
#define U_BOOST         VOLTS(1.0)
#define V_PER_HZ        VOLTS(0.12)
#define IQ_MAX          AMPS(2.0)
/* Braking (regenerative) current limit: the 24 V adapter can't take energy
 * back, so hard braking pumps up the DC bus, the adapter drops out and the
 * bus collapses (the undervoltage faults at the 120 -> 40 Hz demo step).
 * Decelerations are left mostly to friction and the load. */
#define IQ_REGEN        AMPS(0.3)
/* Speed PI on the error in Hz (electrical): iq (Q15 of FOC_I_SCALE) per
 * Hz, and the integral's step per ms in 1/256 of that. */
#define KP_SPEED        ((int32_t)(0.01 / FOC_I_SCALE * 32768))      /* 0.01 A/Hz */
#define KI_SPEED        ((int32_t)(0.0005 / FOC_I_SCALE * 32768 * 256))  /* 0.0005 A/Hz/ms */

static const int16_t quarter[65] = {
    0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179, 7962, 8739, 9512,
    10278, 11039, 11793, 12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530, 18204, 18868,
    19519, 20159, 20787, 21403, 22005, 22594, 23170, 23731, 24279, 24811, 25329, 25832, 26319,
    26790, 27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956, 30273, 30571, 30852, 31113,
    31356, 31580, 31785, 31971, 32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757, 32767,
};

int16_t foc_sin(uint16_t th)
{
    uint16_t f = th & 0x3FFF;
    if (th & 0x4000)
        f = (uint16_t)(0x4000 - f);
    uint16_t i = f >> 8;
    int16_t s = quarter[i];
    if (i < 64)
        s = (int16_t)(s + (((int32_t)(quarter[i + 1] - s) * (int16_t)(f & 0xFF)) >> 8));
    return th & 0x8000 ? (int16_t)-s : s;
}

int16_t foc_cos(uint16_t th)
{
    return foc_sin((uint16_t)(th + 0x4000));
}

static int16_t sat16(int32_t x)
{
    return x > 32767 ? 32767 : x < -32768 ? -32768 : (int16_t)x;
}

static int16_t mul(int16_t a, int16_t b)
{
    return (int16_t)(((int32_t)a * b) >> 15);
}

static int16_t pi_step(pi_t *p, int16_t err, int16_t lim)
{
    int32_t l = (int32_t)lim << 15;
    p->integ += (int32_t)p->ki * err;
    if (p->integ > l)
        p->integ = l;
    if (p->integ < -l)
        p->integ = -l;
    int32_t out = (((int32_t)p->kp * err) >> 15) + (p->integ >> 15);
    return out > lim ? lim : out < -lim ? (int16_t)-lim : (int16_t)out;
}

static void pi_init(pi_t *p, int16_t kp, int16_t ki)
{
    p->kp = kp;
    p->ki = ki;
    p->integ = 0;
}

/* Space-vector modulation (min-max injection). ualpha/ubeta in Q15 of
 * FOC_U_SCALE; kdc = 2^27 / Udc (ADC result, 32760 = 60.8 V)
 * compensates the DC-bus voltage. Duty 0..32767. */
void foc_svm(int16_t ualpha, int16_t ubeta, int32_t kdc, int16_t duty[3])
{
    int16_t ma = sat16(((int32_t)ualpha * kdc) >> 12);
    int16_t mb = sat16(((int32_t)ubeta * kdc) >> 12);
    int16_t v[3];
    v[0] = ma;
    v[1] = sat16(-(ma >> 1) + (((int32_t)mb * 28378) >> 15));
    v[2] = sat16(-(ma >> 1) - (((int32_t)mb * 28378) >> 15));
    int16_t mx = v[0], mn = v[0];
    for (int16_t k = 1; k < 3; k++) {
        if (v[k] > mx)
            mx = v[k];
        if (v[k] < mn)
            mn = v[k];
    }
    int32_t off = -(((int32_t)mx + mn) >> 1);
    for (int16_t k = 0; k < 3; k++) {
        int32_t d = 16384 + (((v[k] + off) * 18919L) >> 15);    /* 1 / sqrt 3 */
        duty[k] = d < 0 ? 0 : d > 32767 ? 32767 : (int16_t)d;
    }
}

void foc_init(foc_t *f, uint16_t kind)
{
    f->kind = kind;
    f->th_ol = 0;
    f->f_ol = 0;
    f->spd_ref = 0;
    pi_init(&f->pid, KP_D, KI_D);
    f->cpd = (dsp_pi_t){KP_D, KI_D, 0, 0, 0, 0, 0};
    f->cpq = (dsp_pi_t){KP_Q, KI_Q, 0, 0, 0, 0, 0};
    pi_init(&f->piq, KP_Q, KI_Q);
    pi_init(&f->peg, KP_OD, KI_OD);
    pi_init(&f->ped, KP_OQ, KI_OQ);
    f->pis.integ = 0;
    f->id_ref = f->iq_ref = 0;
    f->id = f->iq = f->ud = f->uq = 0;
    f->th_est = 0;
    f->w_est = 0;
    f->w_integ = 0;
    f->ig_hat = f->id_hat = 0;
    f->eg = f->ed = 0;
    f->w_filt = 0;
    f->sensorless = 0;
    f->stall_ticks = 0;
    f->slow = 0;
    f->kdc = (1L << 27) / 13000;                    /* 2^27 / Udc, about 24 V until measured */
    f->inv_bemf = 0;
    f->limq = 0;
    f->stalled = 0;
    f->th_err = 0;
    f->locked = 0;
    f->blend = 0;
    f->tick = 0;
    f->phase_ticks = 0;
    f->speed_hz = 0;
    f->ualpha = f->ubeta = 0;
    f->ua_prev = f->ub_prev = 0;
    f->lim = 0;                         /* until the first foc_update */
    f->s = 0;
    f->c = 32767;
}

/* Back-EMF observer in the estimated frame and tracking observer. ia, ib
 * are alpha-beta currents; u the voltage applied over the coming period. */
static void observer(foc_t *f, int16_t ial, int16_t ibe)
{
    uint16_t th = (uint16_t)(f->th_est >> 16);
    int16_t s = foc_sin(th), c = foc_cos(th);
    int16_t ig = sat16((((int32_t)ial * c) >> 15) + (((int32_t)ibe * s) >> 15));
    int16_t idl = sat16((((int32_t)ibe * c) >> 15) - (((int32_t)ial * s) >> 15));
    int16_t ug = sat16((((int32_t)f->ua_prev * c) >> 15) + (((int32_t)f->ub_prev * s) >> 15));
    int16_t udl = sat16((((int32_t)f->ub_prev * c) >> 15) - (((int32_t)f->ua_prev * s) >> 15));
    /* BEMF estimates: PI on the model's current error. */
    f->eg = pi_step(&f->peg, sat16((int32_t)f->ig_hat - ig), 32000);
    f->ed = pi_step(&f->ped, sat16((int32_t)f->id_hat - idl), 32000);
    /* Current model, one step ahead. */
    int16_t wlq = mul(f->w_est, WL_Q), wld = mul(f->w_est, WL_D);
    int32_t dg = (int32_t)ug - mul(R_S, ig) + mul(wlq, idl) - f->eg;
    int32_t dd = (int32_t)udl - mul(R_S, idl) - mul(wld, ig) - f->ed;
    f->ig_hat = sat16(f->ig_hat + ((dg * G_D) >> 12));
    f->id_hat = sat16(f->id_hat + ((dd * G_Q) >> 12));
    /* Angle error: -e_gamma / e_delta (rotor ahead of the estimate > 0),
     * with 1 / |e_delta| from the 1 kHz step. e_gamma is clamped to
     * +-|e_delta| / 2 first: the error saturates at 0.5 rad anyway, and the
     * product stays below 2^23. */
    int16_t err = 0;
    if (f->inv_bemf) {
        int16_t lim = (int16_t)((f->w_est >= 0 ? f->ed : -f->ed) >> 1);
        int16_t eg = f->eg > lim ? lim : f->eg < -lim ? (int16_t)-lim : f->eg;
        int32_t q = ((int32_t)-eg * f->inv_bemf) >> 9;
        err = q > 16384 ? 16384 : q < -16384 ? -16384 : (int16_t)q;
        if (f->w_est < 0)
            err = (int16_t)-err;
    }
    f->th_err = err;
    if (!f->sensorless && f->kind != FOC_OPENLOOP) {
        /* Start-up: the ramp's speed preloads the tracking observer, so
         * only the angle has to converge (Hz << 16 to Q15 of F_SCALE). */
        f->w_integ = f->f_ol * 41;
    } else if (f->kind == FOC_OPENLOOP) {
        f->w_integ = f->f_ol * 41;
    }
    f->w_integ += (int32_t)KI_T * err;
    if (f->w_integ > (32000L << 15))
        f->w_integ = 32000L << 15;
    if (f->w_integ < -(32000L << 15))
        f->w_integ = -(32000L << 15);
    f->w_est = sat16((((int32_t)KP_T * err) >> 15) + (f->w_integ >> 15));
    f->th_est += (uint32_t)((int32_t)f->w_est * TH_PER_W);
    f->w_filt = (int16_t)(f->w_filt + ((f->w_est - f->w_filt) >> 5));
}

/* The current path with the library's assembly kernels (libs/core):
 * Clarke, Park, the two PIs (dsp_pi: Q31 integrator, the same law as
 * pi_step), inverse Park and SVM; the DC-bus scaling (kdc) stays in C. */
void foc_current(foc_t *f, int16_t ia, int16_t ib, int16_t ic, int16_t duty[3])
{
    dsp_3ph_t i3 = {ia, ib, ic};
    dsp_2ph_t iab, uab, m;
    dsp_sincos_t sc = {f->s, f->c};
    dsp_dq_t idq, udq;
    dsp_3ph_t d3;
    dsp_clarke_asm(&i3, &iab);
    f->ial = iab.alpha;
    f->ibe = iab.beta;
    f->ua_prev = f->ualpha;
    f->ub_prev = f->ubeta;
    if (f->kind != FOC_SCALAR) {
        dsp_park_asm(&iab, &sc, &idq);
        f->id = idq.d;
        f->iq = idq.q;
        f->cpd.upper = f->lim;
        f->cpd.lower = (int16_t)-f->lim;
        f->ud = dsp_pi_asm(&f->cpd, sat16((int32_t)f->id_ref - f->id));
        int16_t limq = f->limq < f->lim ? f->limq : f->lim;
        f->cpq.upper = limq;
        f->cpq.lower = (int16_t)-limq;
        f->uq = dsp_pi_asm(&f->cpq, sat16((int32_t)f->iq_ref - f->iq));
    }
    udq.d = f->ud;
    udq.q = f->uq;
    dsp_park_inv_asm(&udq, &sc, &uab);
    f->ualpha = uab.alpha;
    f->ubeta = uab.beta;
    m.alpha = sat16(((int32_t)uab.alpha * f->kdc) >> 12);       /* / Udc */
    m.beta = sat16(((int32_t)uab.beta * f->kdc) >> 12);
    dsp_svm_asm(&m, &d3);
    duty[0] = d3.a;
    duty[1] = d3.b;
    duty[2] = d3.c;
}

void foc_update(foc_t *f)
{
    int16_t lim = (int16_t)(((int32_t)f->udc * 29491) >> 15);    /* 0.9 Udc / sqrt 3 */
    int16_t target = f->speed_req_hz;
    int32_t step = (int32_t)RAMP_HZ_PER_S * 65536 / 10000;
    uint16_t th, dth = 0;                                       /* this sample's angle, one tick of it */
    f->lim = lim;

    /* Slowly changing quantities, once per ms each, on different ticks
     * (a software division costs over 1000 cycles):
     * - kdc = 2^27 / Udc for the DC-bus compensation: one Newton-Raphson
     *   step, k += k (2^27 - Udc k) / 2^27, tracks the slow DC bus without
     *   dividing;
     * - the q-axis voltage limit sqrt(lim^2 - ud^2) ~ lim - ud^2 / (2 lim)
     *   (1 / lim from kdc; lim = 0.9 Udc), for |ud| up to 0.7 lim;
     * - the observer's 1 / |e_delta|: a division. */
    if (++f->slow >= 10)
        f->slow = 0;
    if (f->slow == 0) {
        int16_t u = f->udc < 4000 ? 4000 : f->udc;
        int32_t d = (1L << 27) - (int32_t)u * f->kdc;
        f->kdc += (f->kdc * (d >> 12)) >> 15;
    } else if (f->slow == 3) {
        int16_t ud = f->ud < 0 ? (int16_t)-f->ud : f->ud;
        if (ud > (int16_t)(((int32_t)lim * 22938) >> 15))           /* 0.7 lim */
            f->limq = (int16_t)(((int32_t)lim * 23396) >> 15);      /* 0.714 lim */
        else
            f->limq = (int16_t)(lim - (((((int32_t)ud * ud) >> 15) * f->kdc >> 12) * 18204 >> 15));
    } else if (f->slow == 6) {
        int16_t den = f->w_est >= 0 ? f->ed : (int16_t)-f->ed;
        f->inv_bemf = den > VOLTS(0.15) ? (1L << 24) / den : 0;
    }

    if (f->phase_ticks < FOC_ALIGN_TICKS)
        f->phase_ticks++;
    int aligning = f->phase_ticks < FOC_ALIGN_TICKS;

    /* Open-loop ramp (scalar, start-up, open-loop FOC). */
    if (!aligning) {
        int32_t want = (int32_t)target << 16;
        if (f->kind == FOC_SENSORLESS && !f->sensorless)
            want = (int32_t)(target >= 0 ? MERGE_HZ + 5 : -MERGE_HZ - 5) << 16;
        if (f->f_ol < want - step)
            f->f_ol += step;
        else if (f->f_ol > want + step)
            f->f_ol -= step;
        else
            f->f_ol = want;
        f->th_ol += (uint32_t)((f->f_ol >> 4) * 105);         /* Hz<<16 * 2^16 / 10^4 */
    }
    uint16_t dth_ol = aligning ? 0 : (uint16_t)(((f->f_ol >> 4) * 105) >> 16);
    if (f->kind == FOC_BENCH) {
        f->s = 0;                                               /* angle 0 */
        f->c = 32767;
        return;
    }
    observer(f, f->ial, f->ibe);
    uint16_t dth_obs = (uint16_t)(((int32_t)f->w_est * TH_PER_W) >> 16);

    if (f->kind == FOC_SCALAR) {
        int16_t hz = (int16_t)(f->f_ol >> 16);
        int32_t u = aligning ? U_BOOST : U_BOOST + (int32_t)(hz < 0 ? -hz : hz) * V_PER_HZ;
        if (u > lim)
            u = lim;
        th = aligning ? 0 : (uint16_t)(f->th_ol >> 16);
        dth = dth_ol;
        f->ud = (int16_t)u;
        f->uq = 0;
        f->speed_hz = (int16_t)(f->f_ol >> 16);
    } else {
        if (aligning) {
            th = 0;
            f->id_ref = (int16_t)((int32_t)I_ALIGN * f->phase_ticks / FOC_ALIGN_TICKS);
            f->iq_ref = 0;
        } else if (f->kind == FOC_OPENLOOP || !f->sensorless) {
            th = (uint16_t)(f->th_ol >> 16);
            dth = dth_ol;
            f->id_ref = 0;
            f->iq_ref = f->f_ol >= 0 ? I_START : (int16_t)-I_START;
            if (f->kind == FOC_SENSORLESS) {
                int16_t hz = (int16_t)(f->f_ol >> 16);
                int16_t e = f->th_err < 0 ? (int16_t)-f->th_err : f->th_err;
                if ((hz >= MERGE_HZ || hz <= -MERGE_HZ) && e < 8192)   /* 0.25 rad */
                    f->locked++;
                else
                    f->locked = 0;
                if (f->locked > 100) {
                    f->sensorless = 1;
                    f->blend = 0;
                    f->th_off = (int16_t)((uint16_t)(f->th_ol >> 16) - (uint16_t)(f->th_est >> 16));
                    f->pis.integ = (int32_t)f->iq_ref << 8;
                    f->spd_ref = f->f_ol;           /* the speed loop starts from here */
                }
            }
            f->speed_hz = (int16_t)(f->f_ol >> 16);
        } else {
            /* Blend from the ramp's angle to the observer's over 0.2 s. */
            if (f->blend < 2048)
                f->blend++;
            th = (uint16_t)((uint16_t)(f->th_est >> 16) +
                            (int16_t)(((int32_t)f->th_off * (2048 - f->blend)) >> 11));
            dth = dth_obs;
            f->id_ref = 0;
            f->speed_hz = (int16_t)(((int32_t)f->w_filt * 400) >> 15);
            /* Stall: speed estimate far below the observer's lower limit, or
             * the back-EMF not on the delta axis, for 0.2 s. */
            int16_t sp = f->speed_hz < 0 ? (int16_t)-f->speed_hz : f->speed_hz;
            int16_t ed = f->speed_hz < 0 ? (int16_t)-f->ed : f->ed;
            if (sp < MERGE_HZ / 3 || ed < VOLTS(0.3))
                f->stall_ticks++;
            else if (f->stall_ticks)
                f->stall_ticks--;
            if (f->stall_ticks > 2000)
                f->stalled = 1;
            if (++f->tick >= 10) {                          /* speed loop, 1 kHz */
                f->tick = 0;
                /* The reference ramps to the request (RAMP_HZ_PER_S): a step
                 * from 45 to 100 Hz right after the switch to the observer
                 * asked for full current while its angle was still being
                 * blended in, and the rotor was lost (stall). */
                int32_t want = (int32_t)target << 16, rs = (int32_t)RAMP_HZ_PER_S * 65536 / 1000;
                if (f->spd_ref < want - rs)
                    f->spd_ref += rs;
                else if (f->spd_ref > want + rs)
                    f->spd_ref -= rs;
                else
                    f->spd_ref = want;
                int32_t e = (f->spd_ref >> 16) - f->speed_hz;
                if (e > 200)
                    e = 200;
                if (e < -200)
                    e = -200;
                /* Motoring up to IQ_MAX, braking up to IQ_REGEN. */
                int32_t hi = f->speed_hz >= 0 ? IQ_MAX : IQ_REGEN;
                int32_t lo = f->speed_hz >= 0 ? -IQ_REGEN : -IQ_MAX;
                f->pis.integ += KI_SPEED * e;
                if (f->pis.integ > (hi << 8))
                    f->pis.integ = hi << 8;
                if (f->pis.integ < (lo << 8))
                    f->pis.integ = lo << 8;
                int32_t iq = KP_SPEED * e + (f->pis.integ >> 8);
                f->iq_ref = (int16_t)(iq > hi ? hi : iq < lo ? lo : iq);
            }
        }
    }
    /* The next sample comes one tick later: its angle is this one plus a
     * tick's worth (the old fast loop computed the angle in the same tick
     * as it used it). */
    th = (uint16_t)(th + dth);
    f->s = foc_sin(th);
    f->c = foc_cos(th);
}
