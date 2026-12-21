/* Inertia: the live estimate (jl_*), and the speed step test with its
 * own estimate (spdtest_*, inertia_estimate). In the step test, the torque that goes into
 * acceleration is Kt (iq - iq_f(w)), with Kt = 1.5 pp Ke and iq_f the
 * friction (and load) current, a straight line through the two steady
 * states; over a whole step, J = Kt Int (iq - iq_f) dt / delta w_mech.
 * Integrating over the step needs neither a derivative of the noisy speed
 * estimate nor its delay to be known. Both steps give an estimate; they
 * should agree. */
#include "inertia.h"

#define PI_F    3.14159265f
#define N_AVG   100                 /* ms averaged for a steady state */

/* ---- Live estimate ---- */
#define JL_ALPHA        0.1f        /* each low-pass stage, per 1 ms sample */
#define JL_TAU          (0.001f * (1 - JL_ALPHA) / JL_ALPHA)    /* its time constant, s */
#define JL_DELAY        3           /* ms: iq delayed by the speed estimate's lag */
#define JL_SETTLE       50          /* samples after a gap before fitting */
#define JL_EXCITE       250.0f      /* Hz/s: above, excitation for the inertia */
#define JL_LAMBDA       0.998f      /* forgetting at full excitation (0.5 s memory) */
#define JL_DF_FULL      500.0f      /* Hz/s: full excitation; less forgets less */
#define JL_MIN_EXCITED  200         /* excited samples before the gains follow */
#define JL_A_MIN        0.02f       /* plausible a, A per kHz/s (J about 0.3 .. 30 */
#define JL_A_MAX        2.0f        /* x 10^-6 kg m^2 for this motor's Kt) */

void jl_init(jlive_t *j)
{
    j->head = j->tail = 0;
    j->settle = 0;
    j->updates = j->excited = 0;
    j->overflows = 0;
    j->a_used = 0;
    for (uint16_t r = 0; r < 3; r++) {
        j->theta[r] = 0;
        for (uint16_t c = 0; c < 3; c++)
            j->p[r][c] = r == c ? 1.0f : 0;
    }
}

void jl_push(jlive_t *j, const foc_t *f, uint16_t stamp)
{
    if (f->tick != 0 || f->blend < 2048)        /* once per speed-loop tick, on the observer */
        return;
    /* On the back-EMF above 25 Hz only: below, HFI's speed ripple and the
     * cogging's real one (neither in iq) passed as strong accelerations
     * and pulled the inertia to a third (84000 samples in 30 min of the
     * demo with its 2-20 Hz segments). A gap restarts the filters. */
    int16_t hz = (int16_t)(((int32_t)f->w_filt * 400) >> 15);
    if (f->hfi || (hz < 25 && hz > -25))
        return;
    uint16_t k = j->head % JL_RING;
    j->w[k] = f->w_filt;
    j->iq[k] = f->iq_ref;
    j->stamp[k] = stamp;
    j->head++;
}

static void rls(jlive_t *j, const float phi[3], float y, float lambda)
{
    float pp[3], den = lambda, e = y;
    for (uint16_t r = 0; r < 3; r++) {
        pp[r] = j->p[r][0] * phi[0] + j->p[r][1] * phi[1] + j->p[r][2] * phi[2];
        den += phi[r] * pp[r];
        e -= j->theta[r] * phi[r];
    }
    float inv = 1.0f / den, il = 1.0f / lambda;
    for (uint16_t r = 0; r < 3; r++) {
        float k = pp[r] * inv;
        j->theta[r] += k * e;
        for (uint16_t c = r; c < 3; c++) {
            float v = (j->p[r][c] - k * pp[c]) * il;
            j->p[r][c] = j->p[c][r] = v;        /* kept symmetric */
        }
    }
}

void jl_process(jlive_t *j)
{
    while (j->tail != j->head) {
        if ((uint16_t)(j->head - j->tail) > JL_RING) {
            j->tail = j->head;
            j->settle = 0;
            j->overflows++;
            break;
        }
        uint16_t k = j->tail % JL_RING;
        float f = (float)j->w[k] * (float)FOC_F_SCALE / 32768;
        uint16_t stamp = j->stamp[k];
        j->tail++;
        float sg = f >= 0 ? 1.0f : -1.0f;
        float x[3] = {f, (float)j->iq[k] * (float)FOC_I_SCALE / 32768, sg};
        if (j->settle == 0 || (uint16_t)(stamp - j->last_stamp) != 10) {
            /* Start, or a gap (stopped, restarted): filters from here. */
            for (uint16_t i = 0; i < 3; i++)
                j->lp1[i] = j->lp2[i] = x[i];
            for (uint16_t d = 0; d <= JL_DELAY; d++)
                j->iq_hist[d] = j->iq[k];
            j->settle = 1;
            j->last_stamp = stamp;
            continue;
        }
        j->last_stamp = stamp;
        for (uint16_t d = JL_DELAY; d > 0; d--)
            j->iq_hist[d] = j->iq_hist[d - 1];
        j->iq_hist[0] = j->iq[k];
        x[1] = (float)j->iq_hist[JL_DELAY] * (float)FOC_I_SCALE / 32768;
        for (uint16_t i = 0; i < 3; i++) {
            j->lp1[i] += JL_ALPHA * (x[i] - j->lp1[i]);
            j->lp2[i] += JL_ALPHA * (j->lp1[i] - j->lp2[i]);
        }
        if (j->settle < JL_SETTLE) {
            j->settle++;
            continue;
        }
        /* s L f = (lp1 - lp2) / tau: the second stage's input minus its
         * output, over its time constant. */
        float df = (j->lp1[0] - j->lp2[0]) / JL_TAU;
        float phi[3] = {df * 0.001f, j->lp2[2], j->lp2[0] * 0.01f};
        int excited = df > JL_EXCITE || df < -JL_EXCITE;
        /* Only strong accelerations (steps: the autotuner's probes) are
         * fitted. Gentle ramps (the demo's and the start's 80 Hz/s) need
         * 16 mA of acceleration current, the size of the friction model's
         * error; at steady speed the speed loop answers the estimate's
         * ripple, which correlates iq with the noisy df (closed-loop
         * bias). Both pulled the inertia 10-20 % low over minutes. In
         * between, the estimate holds. */
        if (!excited)
            continue;
        /* Forget in proportion to the excitation's information, (df /
         * DF_FULL)^2. */
        float x2 = df * df * (1.0f / (JL_DF_FULL * JL_DF_FULL));
        rls(j, phi, j->lp2[1], 1.0f - (1.0f - JL_LAMBDA) * (x2 < 1.0f ? x2 : 1.0f));
        j->updates++;
        if (excited)
            j->excited++;
    }
}

int jl_gains(jlive_t *j, float f_hz, float ki_ratio, int32_t *kp, int32_t *ki)
{
    float a = j->theta[0];
    if (j->excited < JL_MIN_EXCITED || a < JL_A_MIN || a > JL_A_MAX || !(f_hz > 0))
        return 0;
    j->a_used = j->a_used ? j->a_used + 0.2f * (a - j->a_used) : a;
    /* Plant d f / dt = iq / a_A; PI iq = kp e + ki Int e, zeta = 1:
     * kp = 2 ws a_A, ki = ws^2 a_A (times ki_ratio). */
    float a_a = j->a_used * 0.001f, ws = 2 * PI_F * f_hz;
    const float q = 32768.0f / (float)FOC_I_SCALE;
    *kp = (int32_t)(2 * ws * a_a * q + 0.5f);
    *ki = (int32_t)(ki_ratio * ws * ws * a_a * 0.001f * q * 256 + 0.5f);
    return *kp >= 1 && *ki >= 1;
}

float jl_load(const jlive_t *j, float f_hz, float df_hz_s)
{
    if (!j->a_used)
        return 0;
    float iq = j->theta[1] + j->theta[2] * f_hz * 0.01f + j->a_used * df_hz_s * 0.001f;
    return iq > 0 ? iq : 0;
}

float jl_inertia(const jlive_t *j, const motor_t *m)
{
    /* a_A = 2 pi J / (pp Kt), Kt = 1.5 pp Ke */
    if (!j->a_used)
        return 0;
    return j->a_used * 0.001f * m->pole_pairs * 1.5f * m->pole_pairs * m->ke / (2 * PI_F);
}

/* ---- Speed step test ---- */

void spdtest_start(spdtest_t *s, int16_t s0, int16_t s1)
{
    s->idx = 0;
    s->s0 = s0;
    s->s1 = s1;
    s->dist = 0;
}

int spdtest_tick(spdtest_t *s, foc_t *f, volatile int16_t *speed_req)
{
    if (f->tick != 0 || f->blend < 2048)        /* once per speed-loop tick */
        return 0;
    int16_t hz = s->idx == SPD_PRE ? s->s1 : s->idx == SPD_PRE + SPD_HOLD ? s->s0 : 0;
    if (hz) {
        *speed_req = hz;
        f->speed_req_hz = hz;
        f->spd_ref = (int32_t)hz << 16;         /* a step: no reference ramp */
    }
    if (s->idx == SPD_DIST)
        f->iq_dist = s->dist;
    s->w[s->idx] = f->w_filt;
    s->iq[s->idx] = f->iq_ref;
    if (++s->idx < SPD_N)
        return 0;
    f->iq_dist = 0;
    return 1;
}

static float mean(const int16_t *v, uint16_t from, uint16_t n)
{
    int32_t sum = 0;
    for (uint16_t k = from; k < from + n; k++)
        sum += v[k];
    return (float)sum / n;
}

/* J from one step: samples [a, b), steady states (w0, i0) before and
 * (w1, i1) at the end. */
static float step_j(const spdtest_t *s, uint16_t a, uint16_t b, float w0, float i0, float w1,
                    float i1, float kt)
{
    const float w_hz = (float)FOC_F_SCALE / 32768, i_a = (float)FOC_I_SCALE / 32768;
    float slope = (i1 - i0) / (w1 - w0), sum = 0;
    for (uint16_t k = a; k < b; k++)
        sum += (float)s->iq[k] - (i0 + slope * ((float)s->w[k] - w0));
    float torque_dt = kt * sum * i_a * 0.001f;                  /* N m s */
    return torque_dt / ((w1 - w0) * w_hz * 2 * PI_F);           /* w_hz: electrical; / pp below */
}

const char *inertia_estimate(const spdtest_t *s, const motor_t *m, inertia_result_t *r)
{
    const uint16_t up = SPD_PRE, down = SPD_PRE + SPD_HOLD;
    float kt = 1.5f * m->pole_pairs * m->ke;
    float w0 = mean(s->w, 0, N_AVG), i0 = mean(s->iq, 0, N_AVG);
    float w1 = mean(s->w, down - N_AVG, N_AVG), i1 = mean(s->iq, down - N_AVG, N_AVG);
    float w2 = mean(s->w, SPD_N - N_AVG, N_AVG), i2 = mean(s->iq, SPD_N - N_AVG, N_AVG);
    float dw = (float)(s->s1 - s->s0) * 32768 / (float)FOC_F_SCALE;
    if (w1 - w0 < 0.8f * dw || w1 - w2 < 0.8f * dw)
        return "the speed did not follow the steps";
    /* delta w_mech = delta w_el / pp: J = pp Kt Int / delta w_el. */
    r->j_up = m->pole_pairs * step_j(s, up, down, w0, i0, w1, i1, kt);
    r->j_down = m->pole_pairs * step_j(s, down, SPD_N, w1, i1, w2, i2, kt);
    if (!(r->j_up > 0) || !(r->j_down > 0))
        return "negative inertia";
    r->j = 0.5f * (r->j_up + r->j_down);
    float d = r->j_up - r->j_down;
    if ((d < 0 ? -d : d) > 0.5f * r->j)
        return "up and down estimates differ by more than 50 %";
    return 0;
}
