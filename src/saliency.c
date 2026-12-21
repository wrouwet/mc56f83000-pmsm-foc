/* Saliency at standstill (saliency.h). Angle 0 (FOC_BENCH):
 *  1. ramp a d current to i_al and hold it: the rotor on the d axis;
 *  2. the current to 0 (50 ms);
 *  3. hold the current PIs' outputs (gains 0, the voltage in the
 *     integrators, as ident.c's step does) and, for each angle, apply +-u
 *     along theta, alternating every tick, the first tick half (the
 *     current swings around 0); sum |delta id| and delta iq signed by
 *     delta id, in the theta frame (foc_current's Park uses the angle set
 *     here the tick before).
 * foc_init restores the gains at the next start. */
#include "saliency.h"

enum { SA_ALIGN, SA_ZERO, SA_INJ };

#define T_RAMP          2500
#define T_ALIGN         5000
#define T_ZERO          500

void sal_start(sal_t *s, int16_t i_align, int16_t u, uint16_t al_ang)
{
    s->al_ang = al_ang;
    s->step = SA_ALIGN;
    s->tick = 0;
    s->ang = 0;
    s->i_al = i_align;
    s->u = u;
    for (uint16_t k = 0; k < SAL_NANG; k++)
        s->sd[k] = s->sq[k] = 0;
}

static void set_angle(foc_t *f, uint16_t ang)
{
    uint16_t th = (uint16_t)((uint32_t)ang * 65536 / SAL_NANG);
    f->s = foc_sin(th);
    f->c = foc_cos(th);
}

int sal_step(sal_t *s, foc_t *f)
{
    f->iq_ref = 0;
    switch (s->step) {
    case SA_ALIGN:
        f->id_ref = s->tick < T_RAMP ? (int16_t)((int32_t)s->i_al * s->tick / T_RAMP) : s->i_al;
        if (++s->tick >= T_ALIGN) {
            s->tick = 0;
            s->step = SA_ZERO;
        }
        break;
    case SA_ZERO:
        f->id_ref = 0;
        if (++s->tick >= T_ZERO) {
            s->tick = 0;
            f->cpd.kp = f->cpd.ki = 0;
            f->cpq.kp = f->cpq.ki = 0;
            f->cpq.integ = 0;
            s->step = SA_INJ;
        }
        break;
    case SA_INJ: {
        if (s->tick > SAL_SKIP) {
            int16_t dd = (int16_t)(f->id - s->d_prev), dq = (int16_t)(f->iq - s->q_prev);
            s->sd[s->ang] += dd < 0 ? -dd : dd;
            s->sq[s->ang] += dd < 0 ? -dq : dq;
        }
        s->d_prev = f->id;
        s->q_prev = f->iq;
        if (++s->tick >= SAL_N) {
            s->tick = 0;
            if (++s->ang >= SAL_NANG) {
                f->cpd.integ = 0;
                return 1;
            }
        }
        /* The next tick's voltage and angle: half a step first, then +-u. */
        int16_t u = s->tick == 0 ? (int16_t)(s->u >> 1) : (s->tick & 1) ? (int16_t)-s->u : s->u;
        f->cpd.integ = (int32_t)u << 16;
        break;
    }
    }
    /* foc_update (FOC_BENCH) set angle 0; during the injection, theta. */
    set_angle(f, s->step == SA_INJ ? s->ang : s->al_ang);
    return 0;
}

/* atan2 in degrees, within about 0.3 degrees (main loop, no libm). */
static float atan2_deg(float y, float x)
{
    float ax = x < 0 ? -x : x, ay = y < 0 ? -y : y;
    if (ax == 0 && ay == 0)
        return 0;
    float t = ax > ay ? ay / ax : ax / ay;                  /* 0 .. 1 */
    float a = t * (45.0f - (t - 1) * (14.0f + 3.83f * t));  /* atan t, degrees */
    if (ay > ax)
        a = 90.0f - a;
    if (x < 0)
        a = 180.0f - a;
    return y < 0 ? -a : a;
}

const char *sal_result(const sal_t *s, sal_result_t *r)
{
    const float u = (float)s->u * (float)FOC_U_SCALE / 32768;
    const float i_a = (float)FOC_I_SCALE / 32768;
    const float n = (float)(SAL_N - SAL_SKIP - 1);
    const float cd = 0.98480775f, sd = 0.17364818f;         /* cos, sin 10 degrees */
    float ct = 1, st = 0, c1 = 0, s1 = 0, c2 = 0, s2 = 0, sum = 0;
    for (uint16_t k = 0; k < SAL_NANG; k++) {
        float di = (float)s->sd[k] * i_a / n;               /* A per tick */
        if (di < 0.01f)
            return "no current response";
        float l = u * (float)FOC_TS / di;
        r->l[k] = l;
        r->x[k] = (float)s->sq[k] / (float)s->sd[k];
        sum += l;
        c1 += l * ct;
        s1 += l * st;
        c2 += l * (ct * ct - st * st);
        s2 += l * 2 * st * ct;
        float c = ct * cd - st * sd;                        /* the next angle */
        st = st * cd + ct * sd;
        ct = c;
    }
    const float k2 = 2.0f / SAL_NANG;
    r->l0 = sum / SAL_NANG;
    r->c1 = c1 * k2;
    r->s1 = s1 * k2;
    r->c2 = c2 * k2;
    r->s2 = s2 * k2;
    /* L = L0 + A cos (2 theta - phi): Ld = L0 - A on the rotor's d axis,
     * theta_d = (phi + 180) / 2 (or 180 more: the cos theta part, the
     * magnet's saturation, would tell; too small without a bias). */
    float a2 = r->c2 * r->c2 + r->s2 * r->s2, a = r->l0 * 0.1f;
    if (!(a2 > 0))
        return "no saliency";
    for (uint16_t j = 0; j < 20; j++)
        a = 0.5f * (a + a2 / a);                            /* sqrt */
    r->ld = r->l0 - a;
    r->lq = r->l0 + a;
    float th = atan2_deg(r->s2, r->c2) * 0.5f + 90.0f;
    r->theta_d = th >= 180.0f ? th - 180.0f : th;
    return 0;
}
