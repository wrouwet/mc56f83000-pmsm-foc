/* Field-oriented control of a PMSM in fixed point: Clarke/Park, d-q
 * current PI loops, space-vector modulation, an open-loop start-up ramp,
 * a back-EMF observer in the estimated d-q (gamma-delta) frame with a
 * tracking observer for angle and speed, and a speed PI loop.
 * Motor data and tuning: motor_params.c. 10 kHz fast loop. */
#include "foc.h"

#define PI_F    3.14159265358979
#define Q15F(x) ((int16_t)((x) * 32768.0 + 0.5))
#define VOLTS(v) Q15F((v) / FOC_U_SCALE)

/* The motor-dependent gains are in f->g (motor_params.c). */
#define TH_PER_W 5243                   /* FOC_F_SCALE * Ts * 2^32 / 2^15 */

/* Scalar mode */
#define U_BOOST         VOLTS(1.0)
#define V_PER_HZ        VOLTS(0.12)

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

void foc_init(foc_t *f, uint16_t kind, const foc_gains_t *g)
{
    f->kind = kind;
    f->g = *g;
    f->th_ol = 0;
    f->f_ol = 0;
    f->spd_ref = f->spd_flt = 0;
    for (uint16_t k = 0; k < 32; k++)
        f->wr[k] = 0;
    f->wr_i = 0;
    f->iq_dist = 0;
    f->speed_req_frac = 0;
    f->hfi = 0;
    f->hf_sgn = 1;
    f->hd_prev = f->hq_prev = f->hd = f->hq = 0;
    f->hf_amp = 0;
    f->hf_inv = 0;
    f->pol_p = f->pol_m = 0;
    for (uint16_t k = 0; k < 4; k++)
        f->ha[k] = f->tr[k] = 0;        /* hc, h_learn: kept across starts (the main loop's) */
    f->hn = 0;
    f->h_req = 0;
    f->hf_mix = 0;
    f->iff = f->if_t = 0;
    f->if_iq0 = f->if_d0 = 0;
    for (uint16_t k = 0; k < 4; k++)
        f->ca[k] = 0;                   /* cf, c_learn: kept (the main loop's) */
    f->cn = 0;
    pi_init(&f->pid, g->kp_d, g->ki_d);
    f->cpd = (dsp_pi_t){g->kp_d, g->ki_d, 0, 0, 0, 0, 0};
    f->cpq = (dsp_pi_t){g->kp_q, g->ki_q, 0, 0, 0, 0, 0};
    pi_init(&f->piq, g->kp_q, g->ki_q);
    pi_init(&f->peg, g->kp_od, g->ki_od);
    pi_init(&f->ped, g->kp_oq, g->ki_oq);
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

static void track(foc_t *f, int16_t err);

/* Back-EMF observer in the estimated frame and tracking observer. ia, ib
 * are alpha-beta currents; u the voltage applied over the coming period. */
static int16_t observer(foc_t *f, int16_t ial, int16_t ibe)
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
    int16_t wlq = mul(f->w_est, f->g.wl_q), wld = mul(f->w_est, f->g.wl_d);
    int32_t dg = (int32_t)ug - mul(f->g.r_s, ig) + mul(wlq, idl) - f->eg;
    int32_t dd = (int32_t)udl - mul(f->g.r_s, idl) - mul(wld, ig) - f->ed;
    f->ig_hat = sat16(f->ig_hat + ((dg * f->g.g_d) >> 12));
    f->id_hat = sat16(f->id_hat + ((dd * f->g.g_q) >> 12));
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
    } else if (f->eg > VOLTS(0.3) || f->eg < -VOLTS(0.3)) {
        /* The back-EMF not on the delta axis: the estimate is 90 degrees
         * or more off (at the start, the ramp's angle the estimate starts
         * from leads the rotor's by up to 90 degrees with a large start
         * current). The error saturates towards the rotor (-e_gamma has the
         * sign of the angle error at any angle); with err = 0 here the
         * estimate stayed off and the lock test below passed anyway. */
        err = f->eg > 0 ? -16384 : 16384;
        if (f->w_est < 0)
            err = (int16_t)-err;
    }
    return err;
}

/* Tracking observer: angle error (Q15 of 1 rad) to speed and angle. */
static void track(foc_t *f, int16_t err)
{
    if (!f->sensorless && f->kind != FOC_OPENLOOP && !f->hfi) {
        /* Start-up: the ramp's speed preloads the tracking observer, so
         * only the angle has to converge (Hz << 16 to Q15 of F_SCALE). */
        f->w_integ = f->f_ol * 41;
    } else if (f->kind == FOC_OPENLOOP) {
        f->w_integ = f->f_ol * 41;
    }
    /* On HFI while running, half the bandwidth (kp / 2, ki / 4): its
     * error is noisier than the back-EMF's, and the speed loop turned the
     * estimate's +-5.5 Hz into torque ripple a hand holding the shaft felt
     * (the speed loop is scheduled down with it). */
    int16_t kp = f->g.kp_t, ki = f->g.ki_t;
    if (f->hfi && f->sensorless) {
        kp >>= 1;
        ki >>= 2;
    }
    f->w_integ += (int32_t)ki * err;
    if (f->w_integ > (32000L << 15))
        f->w_integ = 32000L << 15;
    if (f->w_integ < -(32000L << 15))
        f->w_integ = -(32000L << 15);
    f->w_est = sat16((((int32_t)kp * err) >> 15) + (f->w_integ >> 15));
    f->th_est += (uint32_t)((int32_t)f->w_est * TH_PER_W);
    f->w_filt = (int16_t)(f->w_filt + ((f->w_est - f->w_filt) >> 5));
}

/* HFI: the angle error from the response to the injection. The change
 * across the estimate, signed by the change along it, over the change
 * along it, is (Lq - Ld) / (Lq + Ld) sin 2 dtheta; times hf_k the error in
 * radians (for small errors; the rotor's d and -d axes both attract). */
static void hfi_track(foc_t *f)
{
    int16_t a = f->hd < 0 ? (int16_t)-f->hd : f->hd;
    f->hf_amp = (int16_t)(f->hf_amp + ((a - f->hf_amp) >> 6));
    int16_t err = 0;
    /* cos / sin of 2 and 4 theta from this sample's angle (s, c) */
    int16_t c = f->c, s = f->s;
    int16_t c2 = (int16_t)(mul(c, c) - mul(s, s)), s2 = (int16_t)(2 * mul(s, c));
    f->tr[0] = c2;
    f->tr[1] = s2;
    f->tr[2] = (int16_t)(mul(c2, c2) - mul(s2, s2));
    f->tr[3] = (int16_t)(2 * mul(s2, c2));
    if (f->hf_inv) {
        int16_t x = f->hd < 0 ? (int16_t)-f->hq : f->hq;
        int32_t e = (((int32_t)x * f->hf_inv) >> 9);        /* Q15 of x / amp */
        e = (e * f->g.hf_k) >> 12;
        int32_t comp = 0;
        for (uint16_t k = 0; k < 4; k++)
            comp += (int32_t)f->hc[k] * f->tr[k];
        e -= comp >> 15;
        err = e > 16384 ? 16384 : e < -16384 ? -16384 : (int16_t)e;
    }
    f->th_err = err;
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
        if (f->hfi) {
            /* The injection's ripple swings between two samples: their
             * mean is the fundamental, their difference the response. */
            int16_t d = idq.d, q = idq.q;
            f->hd = (int16_t)(d - f->hd_prev);
            f->hq = (int16_t)(q - f->hq_prev);
            idq.d = (int16_t)(((int32_t)d + f->hd_prev) >> 1);
            idq.q = (int16_t)(((int32_t)q + f->hq_prev) >> 1);
            f->hd_prev = d;
            f->hq_prev = q;
        }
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
    if (f->hfi) {
        int32_t u = (int32_t)f->ud + (f->hf_sgn ? f->g.hf_u : -f->g.hf_u);
        f->ud = (int16_t)(u > f->lim ? f->lim : u < -f->lim ? -f->lim : u);
        f->hf_sgn = !f->hf_sgn;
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
    int32_t step = (int32_t)FOC_RAMP_HZ_PER_S * 65536 / 10000;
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
    } else if (f->slow == 8 && f->hfi) {
        f->hf_inv = f->hf_amp > 100 ? (1L << 24) / f->hf_amp : 0;
    }

    if (f->phase_ticks < FOC_ALIGN_TICKS)
        f->phase_ticks++;
    int aligning = f->phase_ticks < FOC_ALIGN_TICKS;

    /* Open-loop ramp (scalar, start-up, open-loop FOC). */
    if (!aligning) {
        int32_t want = (int32_t)target << 16;
        if (f->kind == FOC_SENSORLESS && !f->sensorless)
            want = (int32_t)(target >= 0 ? f->g.merge_hz + 5 : -f->g.merge_hz - 5) << 16;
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
        if (f->hfi) {                                           /* HFI tests: its angle */
            hfi_track(f);
            track(f, f->th_err);
            th = (uint16_t)((f->th_est >> 16) + (((int32_t)f->w_est * TH_PER_W) >> 16));
            f->s = foc_sin(th);
            f->c = foc_cos(th);
            return;
        }
        f->s = 0;                                               /* angle 0 */
        f->c = 32767;
        return;
    }
    int16_t err_b = observer(f, f->ial, f->ibe);
    if (f->iff == 1) {
        /* I/f: HFI on the open-loop axis measures the rotor's lag behind
         * it (small: the current is many times the load's); the estimate
         * is the open-loop angle plus it, its speed the open-loop speed. */
        hfi_track(f);
        f->th_est = f->th_ol + (uint32_t)((int32_t)f->th_err * 20861);    /* Q15 rad to 2^32 */
        f->w_integ = f->f_ol * 41;
        f->w_est = sat16(f->w_integ >> 15);
        f->w_filt = (int16_t)(f->w_filt + ((f->w_est - f->w_filt) >> 5));
    } else if (f->hfi) {
        hfi_track(f);                   /* below hf_on_hz .. hf_off_hz: the injection's angle */
        /* Learning HFI's error map while the back-EMF also sees the rotor
         * (12 .. 30 Hz): the difference of the two errors is HFI's error
         * (the observer's own is the same at every angle). Not 6 theta:
         * the cogging's real 6 f motion reaches the two differently. */
        int16_t hz = (int16_t)(((int32_t)f->w_filt * 400) >> 15);
        if (hz < 0)
            hz = (int16_t)-hz;
        if (f->h_learn && f->inv_bemf && f->sensorless && f->hf_mix == 0 && hz >= 12 && hz <= 30 &&
            f->hn < 60000) {
            int16_t d = sat16((int32_t)f->th_err - err_b);
            for (uint16_t k = 0; k < 4; k++)
                f->ha[k] += ((int32_t)d * f->tr[k]) >> 15;
            f->hn++;
        }
        /* Leaving HFI: the back-EMF's error blended in over 25 ms, the
         * injection still on; then off. */
        int16_t e = f->th_err;
        if (f->hf_mix) {
            e = (int16_t)(((int32_t)err_b * f->hf_mix + (int32_t)e * (256 - f->hf_mix)) >> 8);
            if (++f->hf_mix > 256) {
                f->hfi = 0;
                f->hf_mix = 0;
            }
        }
        f->th_err = e;
        track(f, e);
    } else {
        f->th_err = err_b;
        track(f, err_b);
    }
    if (f->h_req) {
        for (uint16_t k = 0; k < 4; k++) {
            f->hs[k] = f->ha[k];
            f->ha[k] = 0;
        }
        f->hsn = f->hn;
        f->hn = 0;
        for (uint16_t k = 0; k < 4; k++) {
            f->cs[k] = f->ca[k];
            f->ca[k] = 0;
        }
        f->csn = f->cn;
        f->cn = 0;
        f->h_req = 0;
    }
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
        if (aligning && f->kind == FOC_SENSORLESS && f->g.hf_on_hz) {
            /* HFI start: 0.2 s for the injection's angle to settle on the
             * rotor's d or -d axis, 8 alternating 5 ms d current pulses
             * (the one that adds to the magnet's flux saturates the iron,
             * the ripple grows; short: -d is an unstable position), the
             * estimate turned by 180 degrees if it is on -d, 60 ms more. */
            uint16_t t = f->phase_ticks;
            f->hfi = 1;
            f->iq_ref = 0;
            f->id_ref = 0;
            if (t >= 2000 && t < 2400) {
                uint16_t p = (uint16_t)((t - 2000) / 50);
                f->id_ref = (p & 1) ? (int16_t)-f->g.i_pol : f->g.i_pol;
                if ((t - 2000) % 50 >= 20) {
                    int16_t a = f->hd < 0 ? (int16_t)-f->hd : f->hd;
                    if (p & 1)
                        f->pol_m += a;
                    else
                        f->pol_p += a;
                }
            } else if (t == 2400 && f->pol_p < f->pol_m) {
                f->th_est += 0x80000000UL;
            }
            th = (uint16_t)(f->th_est >> 16);
            dth = dth_obs;
            if (t == FOC_ALIGN_TICKS - 1) {
                /* The speed loop from standstill on the injection's angle. */
                f->sensorless = 1;
                f->blend = 2048;
                f->th_off = 0;
                f->pis.integ = 0;
                f->spd_ref = f->spd_flt = 0;
                f->w_integ = 0;
            }
        } else if (aligning) {
            th = 0;
            f->id_ref = (int16_t)((int32_t)f->g.i_align * f->phase_ticks / FOC_ALIGN_TICKS);
            f->iq_ref = 0;
        } else if (f->kind == FOC_OPENLOOP || !f->sensorless) {
            th = (uint16_t)(f->th_ol >> 16);
            dth = dth_ol;
            f->id_ref = 0;
            f->iq_ref = f->f_ol >= 0 ? f->g.i_start : (int16_t)-f->g.i_start;
            if (f->kind == FOC_SENSORLESS) {
                int16_t hz = (int16_t)(f->f_ol >> 16);
                int16_t e = f->th_err < 0 ? (int16_t)-f->th_err : f->th_err;
                /* Locked: the back-EMF on the delta axis and the angle
                 * error below 0.25 rad, for 10 ms. */
                if ((hz >= f->g.merge_hz || hz <= -f->g.merge_hz) && f->inv_bemf && e < 8192)
                    f->locked++;
                else
                    f->locked = 0;
                /* The ramp at the switch-over speed and no lock for 1 s:
                 * the rotor isn't following, or the observer can't see it. */
                if ((hz >= f->g.merge_hz + 5 || hz <= -f->g.merge_hz - 5) && ++f->stall_ticks > 10000)
                    f->stalled = 1;
                if (f->locked > 100) {
                    f->sensorless = 1;
                    f->blend = 0;
                    f->stall_ticks = 0;
                    f->th_off = (int16_t)((uint16_t)(f->th_ol >> 16) - (uint16_t)(f->th_est >> 16));
                    /* The speed loop's integral from the start current's
                     * part on the observer's q axis: the torque current,
                     * what the load takes. Most of a large start current
                     * is on the rotor's d axis; starting from all of it
                     * made a torque step at the switch (45 -> 139 Hz). */
                    f->pis.integ = ((int32_t)f->iq_ref * foc_cos((uint16_t)f->th_off)) >> 3;
                    f->spd_ref = f->spd_flt = f->f_ol;  /* the speed loop starts from here */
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
            /* I/f up to if_on (by the ramped reference), closed loop again
             * above if_off; only on HFI (it keeps the angle). */
            if (f->g.if_on) {
                int32_t ar = f->spd_ref < 0 ? -f->spd_ref : f->spd_ref;
                if (!f->iff && f->hfi && !f->hf_mix && ar <= f->g.if_on) {
                    f->iff = 1;
                    f->if_t = 0;
                    f->th_ol = f->th_est;               /* the current on the rotor's d axis */
                    f->if_iq0 = f->iq_ref;
                    f->if_amp0 = f->hf_amp;
                } else if (f->iff == 1 && ar > f->g.if_off) {
                    /* back to the HFI estimate's frame: the current there
                     * is i_if at the lag; its q part, the torque, starts
                     * the speed loop, its d part ramps out */
                    int16_t d = (int16_t)((uint16_t)(f->th_ol >> 16) - (uint16_t)(f->th_est >> 16));
                    int32_t iq = ((int32_t)f->g.i_if * foc_sin((uint16_t)d)) >> 15;
                    f->if_d0 = (int16_t)(((int32_t)f->g.i_if * foc_cos((uint16_t)d)) >> 15);
                    f->pis.integ = iq << 12;
                    f->spd_flt = f->spd_ref;
                    f->iff = 2;
                    f->if_t = 0;
                }
            }
            if (f->iff == 1) {
                f->f_ol = f->spd_ref;              /* follows the ramped reference */
                th = (uint16_t)(f->th_ol >> 16);
                dth = dth_ol;
            }
            f->speed_hz = (int16_t)(((int32_t)f->w_filt * 400) >> 15);
            int16_t sp = f->speed_hz < 0 ? (int16_t)-f->speed_hz : f->speed_hz;
            int16_t ed = f->speed_hz < 0 ? (int16_t)-f->ed : f->ed;
            /* HFI below hf_on_hz, the back-EMF above hf_off_hz (with the
             * back-EMF on the delta axis); in between, as it was. By the
             * ramped reference: the estimate's ripple (+-5 Hz at 20 Hz)
             * switched back and forth. */
            if (f->g.hf_on_hz) {
                int16_t sr = (int16_t)((f->spd_ref < 0 ? -f->spd_ref : f->spd_ref) >> 16);
                if (f->hfi && !f->hf_mix && sr > f->g.hf_off_hz && sp > f->g.hf_on_hz && f->inv_bemf) {
                    f->hf_mix = 1;                  /* blend over to the back-EMF */
                } else if (!f->hfi && sr < f->g.hf_on_hz) {
                    f->hd_prev = f->id;
                    f->hq_prev = f->iq;
                    f->hfi = 1;
                }
            }
            if (f->iff == 1)
                f->speed_hz = (int16_t)(f->f_ol >> 16);
            /* Stall: speed estimate far below the observer's lower limit, or
             * the back-EMF not on the delta axis, for 0.2 s (on the back-EMF
             * only). */
            if (!f->hfi && (sp < f->g.merge_hz / 3 || ed < VOLTS(0.3)))
                f->stall_ticks++;
            else if (f->stall_ticks)
                f->stall_ticks--;
            if (f->stall_ticks > 2000)
                f->stalled = 1;
            if (++f->tick >= 10) {                          /* speed loop, 1 kHz */
                f->tick = 0;
                /* The reference ramps to the request (FOC_RAMP_HZ_PER_S): a step
                 * from 45 to 100 Hz right after the switch to the observer
                 * asked for full current while its angle was still being
                 * blended in, and the rotor was lost (stall). */
                int32_t want = ((int32_t)target << 16) + f->speed_req_frac, rs = (int32_t)FOC_RAMP_HZ_PER_S * 65536 / 1000;
                if (f->spd_ref < want - rs)
                    f->spd_ref += rs;
                else if (f->spd_ref > want + rs)
                    f->spd_ref -= rs;
                else
                    f->spd_ref = want;
                /* Set-point weighting (2-DOF PI): the proportional term
                 * sees r_p = rf + b (r - rf), rf the reference through a
                 * low-pass at the PI's zero (spd_zf), so a reference step
                 * excites the zero only by b. The error is the same at
                 * steady state, and a gain change makes no jump in iq. */
                int32_t d = f->spd_ref - f->spd_flt, st = ((d >> 9) * f->g.spd_zf) >> 6;
                if (st == 0)
                    f->spd_flt = f->spd_ref;
                else
                    f->spd_flt += st;
                d = f->spd_ref - f->spd_flt;
                int32_t r_p = f->spd_flt + (((d >> 1) * f->g.spd_b) >> 7);
                /* Errors in 1/16 Hz from the filtered estimate: speed_hz,
                 * truncated to whole Hz, made the speed sit 0.5 Hz high
                 * on average and iq step by kp per Hz. */
                /* Below 30 Hz, the speed over one cogging period (1 / 6 f
                 * by the reference, this motor's slots and poles give 6
                 * cogging periods per electrical turn; 8 ms at most): the
                 * speed ripple it makes, which a 10 Hz speed loop can't
                 * take out, stays out of iq. Above, the estimate as it is
                 * (the autotuner's range). */
                f->wr[f->wr_i++ & 31] = f->w_filt;
                int32_t sr = (f->spd_ref < 0 ? -f->spd_ref : f->spd_ref) >> 16, wa = f->w_filt;
                if (sr < 30) {
                    /* at most 8 ms: 17 ms at 10 Hz cost the loop its margin
                     * (it rang at 15 Hz) */
                    int16_t m = sr > 20 ? (int16_t)((167 + sr / 2) / sr) : 8;
                    int32_t sum = 0;
                    for (int16_t k = 1; k <= m; k++)
                        sum += f->wr[(f->wr_i - k) & 31];
                    wa = sum / m;
                }
                int32_t w16 = (wa * 25) >> 7;                     /* 400 * 16 / 32768 */
                int32_t ei = (f->spd_ref >> 12) - w16;
                int32_t e = (r_p >> 12) - w16;
                if (ei > 3200)
                    ei = 3200;
                if (ei < -3200)
                    ei = -3200;
                if (e > 3200)
                    e = 3200;
                if (e < -3200)
                    e = -3200;
                /* Motoring up to iq_max, braking up to iq_regen (the
                 * adapter can't take energy back). Below 20 Hz by the
                 * reference, iq_max both ways: the braking power, torque
                 * times speed, stays below the copper loss there (5.4 W
                 * against 6.2 W at 2 A and 20 Hz), nothing goes back to
                 * the bus. With HFI's +-5 Hz the estimate's sign flipped
                 * at a crawl and held the torque to iq_regen (0.3 A) much
                 * of the time, and to hold against a hand pushing the
                 * rotor back is braking. */
                int fwd = f->speed_hz > 0 || (f->speed_hz == 0 && f->spd_ref >= 0);
                int slow = sr < 20;
                int32_t hi = fwd || slow ? f->g.iq_max : f->g.iq_regen;
                int32_t lo = !fwd || slow ? -f->g.iq_max : -f->g.iq_regen;
                /* Conditional integration: no integrating further into a
                 * limit (the braking limit is low), so the integral
                 * doesn't wind up and overshoot afterwards. */
                /* On HFI, half the bandwidth (kp / 2, ki / 4): the
                 * tracking observer is slower there. */
                int32_t kps = f->g.kp_speed, kis = f->g.ki_speed;
                if (f->hfi) {
                    kps >>= 1;
                    kis >>= 2;
                }
                int32_t iq = ((kps * e) >> 4) + (f->pis.integ >> 12);
                if (!((iq >= hi && ei > 0) || (iq <= lo && ei < 0))) {
                    f->pis.integ += kis * ei;
                    if (f->pis.integ > (hi << 12))
                        f->pis.integ = hi << 12;
                    if (f->pis.integ < (lo << 12))
                        f->pis.integ = lo << 12;
                    iq = ((kps * e) >> 4) + (f->pis.integ >> 12);
                }
                /* Cogging: learning from the PI's output at a crawl, and
                 * the feedforward by angle (cos / sin 6 and 12 theta). */
                int16_t c = f->c, sn = f->s;
                int16_t c2 = (int16_t)(mul(c, c) - mul(sn, sn)), s2 = (int16_t)(2 * mul(sn, c));
                int16_t c4 = (int16_t)(mul(c2, c2) - mul(s2, s2)), s4 = (int16_t)(2 * mul(s2, c2));
                int16_t t[4];
                t[0] = (int16_t)(mul(c4, c2) - mul(s4, s2));                /* 6 theta */
                t[1] = (int16_t)(mul(s4, c2) + mul(c4, s2));
                t[2] = (int16_t)(mul(t[0], t[0]) - mul(t[1], t[1]));        /* 12 theta */
                t[3] = (int16_t)(2 * mul(t[1], t[0]));
                int16_t w = f->speed_hz < 0 ? (int16_t)-f->speed_hz : f->speed_hz;
                if (f->c_learn && !f->iff && f->spd_ref != 0 && sr <= 2 && w <= 10 && f->cn < 60000) {
                    for (uint16_t k = 0; k < 4; k++)
                        f->ca[k] += ((int32_t)iq * t[k]) >> 15;
                    f->cn++;
                }
                /* Fading out by 10 Hz: it halved the cogging's ripple at
                 * 2 Hz, cut it at 5 Hz, did nothing for it at 10 Hz and
                 * added other ripple there. */
                if (sr < 10) {
                    int32_t ff = 0;
                    for (uint16_t k = 0; k < 4; k++)
                        ff += (int32_t)f->cf[k] * t[k];
                    iq += ((ff >> 15) * (10 - sr)) / 10;
                }
                iq += f->iq_dist;
                f->iq_ref = (int16_t)(iq > hi ? hi : iq < lo ? lo : iq);
            }
            /* I/f: the current in, over 50 ms (from the speed loop's q
             * current), held; the speed loop kept at the torque current,
             * i_if times the sine of the lag (no windup, the handover's
             * starting point). Leaving: the d part out over 50 ms. */
            if (f->iff == 1) {
                if (f->if_t < 1000)
                    f->if_t++;
                uint16_t t = f->if_t < 500 ? f->if_t : 500;
                f->id_ref = (int16_t)(((int32_t)f->g.i_if * t) / 500);
                f->iq_ref = (int16_t)(((int32_t)f->if_iq0 * (500 - t)) / 500);
                /* Polarity, 50 ms after the current is in: i_if on the
                 * rotor's d axis adds to the magnet's flux, the iron
                 * saturates, HFI's ripple grows (by about 9 %); on -d (an
                 * unstable position, but friction can hold the rotor there,
                 * and HFI can't tell -d from d) it shrinks: then turn by
                 * 180 degrees. */
                if (f->if_t == 999 && f->hf_amp < f->if_amp0) {
                    f->th_ol += 0x80000000UL;
                    f->if_flips++;
                }
                int16_t d = (int16_t)((uint16_t)(f->th_ol >> 16) - (uint16_t)(f->th_est >> 16));
                f->pis.integ = (((int32_t)f->g.i_if * foc_sin((uint16_t)d)) >> 15) << 12;
                f->spd_flt = f->spd_ref;
            } else if (f->iff == 2) {
                f->id_ref = (int16_t)(((int32_t)f->if_d0 * (500 - f->if_t)) / 500);
                if (++f->if_t >= 500)
                    f->iff = 0;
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
