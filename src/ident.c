/* Rs and Ld identification at standstill (docs/motor-params-design.md,
 * section 5). Angle 0 (FOC_BENCH), the rotor aligned by a d current:
 *  1. ramp the d current to i1 and hold it (0.5 s);
 *  2. hold i1, then i2, 150 ms each, averaging ud and id over the last
 *     50 ms: Rs = (ud2 - ud1) / (id2 - id1), which cancels the inverter's
 *     dead-time voltage (nearly constant with current);
 *  3. back to i1 for 100 ms, then hold the d PI's output and add the
 *     voltage step ud2 - ud1 (so the current ends near i2, with the rotor
 *     still held): log id for 6.4 ms. The rise is exponential with
 *     tau = L / R; from the 20 % and 80 % crossings,
 *     tau = (t80 - t20) / ln 4, which doesn't depend on when the step
 *     reaches the PWM. Ld = Rs tau.
 * The fast loop's foc_current is not touched: the step holds the PI's
 * output by zeroing its gains and setting its integrator (foc_init
 * restores them at the next start). */
#include "ident.h"

enum { ID_ALIGN, ID_RS1, ID_RS2, ID_BACK, ID_STEP };

#define T_RAMP          2500        /* ticks: 0.25 s */
#define T_ALIGN         5000
#define T_RS            1500
#define T_RS_AVG        500
#define T_BACK          1000
#define T_BACK_AVG      200
#define LN4             1.3862944f

void ident_start(ident_t *s, int16_t i1_ref, int16_t i2_ref)
{
    s->step = ID_ALIGN;
    s->tick = 0;
    s->i1_ref = i1_ref;
    s->i2_ref = i2_ref;
    s->sum_u = s->sum_i = 0;
}

int ident_step(ident_t *s, foc_t *f)
{
    f->iq_ref = 0;
    switch (s->step) {
    case ID_ALIGN:
        f->id_ref = s->tick < T_RAMP ? (int16_t)((int32_t)s->i1_ref * s->tick / T_RAMP) : s->i1_ref;
        if (++s->tick >= T_ALIGN) {
            s->tick = 0;
            s->step = ID_RS1;
        }
        break;
    case ID_RS1:
    case ID_RS2:
        f->id_ref = s->step == ID_RS1 ? s->i1_ref : s->i2_ref;
        if (s->tick >= T_RS - T_RS_AVG) {
            s->sum_u += f->ud;
            s->sum_i += f->id;
        }
        if (++s->tick >= T_RS) {
            int16_t u = (int16_t)(s->sum_u / T_RS_AVG), i = (int16_t)(s->sum_i / T_RS_AVG);
            s->tick = 0;
            s->sum_u = s->sum_i = 0;
            if (s->step == ID_RS1) {
                s->u1 = u;
                s->i1 = i;
                s->step = ID_RS2;
            } else {
                s->u2 = u;
                s->i2 = i;
                s->du = (int16_t)(u - s->u1);
                if (s->i2 - s->i1 < 400 || s->du <= 0)  /* under 0.1 A apart */
                    return -1;
                s->step = ID_BACK;
            }
        }
        break;
    case ID_BACK:
        f->id_ref = s->i1_ref;
        if (s->tick >= T_BACK - T_BACK_AVG)
            s->sum_i += f->id;
        if (++s->tick >= T_BACK) {
            s->ibase = (int16_t)(s->sum_i / T_BACK_AVG);
            s->tick = 0;
            /* Hold the d PI's output and step it (Q31 integrator, output
             * = integ >> 16 with kp = ki = 0). */
            f->cpd.kp = f->cpd.ki = 0;
            f->cpd.integ += (int32_t)s->du << 16;
            s->step = ID_STEP;
        }
        break;
    case ID_STEP:
        s->log[s->tick] = (int16_t)(f->id - s->ibase);
        if (++s->tick >= IDENT_NLOG)
            return 1;
        break;
    }
    return 0;
}

void rsp_start(rsp_t *s, int16_t i1_ref, int16_t i2_ref)
{
    s->tick = 0;
    s->i1_ref = i1_ref;
    s->i2_ref = i2_ref;
    s->su = s->si = 0;
}

int rsp_tick(rsp_t *s, foc_t *f)
{
    uint16_t t = s->tick % RSP_T;
    f->id_ref = s->tick < RSP_T ? s->i1_ref : s->i2_ref;
    if (t >= RSP_T - RSP_AVG) {
        s->su += f->ud;
        s->si += f->id;
    }
    if (t == RSP_T - 1) {
        int16_t u = (int16_t)(s->su / RSP_AVG), i = (int16_t)(s->si / RSP_AVG);
        s->su = s->si = 0;
        if (s->tick < RSP_T) {
            s->u1 = u;
            s->i1 = i;
        } else {
            s->u2 = u;
            s->i2 = i;
            f->id_ref = 0;
            return 1;
        }
    }
    s->tick++;
    return 0;
}

float rsp_result(const rsp_t *s)
{
    const float u = (float)FOC_U_SCALE / 32768, i = (float)FOC_I_SCALE / 32768;
    if (s->i2 - s->i1 < 400)                    /* 0.1 A */
        return 0;
    return (float)(s->u2 - s->u1) * u / ((float)(s->i2 - s->i1) * i);
}

/* Time (ticks, interpolated) at which the logged rise first reaches y. */
static float crossing(const int16_t *v, float y)
{
    for (uint16_t j = 1; j < IDENT_NLOG; j++)
        if (v[j] >= y && v[j] > v[j - 1])
            return (float)(j - 1) + (y - v[j - 1]) / (float)(v[j] - v[j - 1]);
    return -1;
}

const char *ident_result(const ident_t *s, ident_result_t *r)
{
    const float u = (float)FOC_U_SCALE / 32768, i = (float)FOC_I_SCALE / 32768;
    int32_t sum = 0;
    for (uint16_t j = IDENT_NLOG - 16; j < IDENT_NLOG; j++)
        sum += s->log[j];
    float fin = (float)sum / 16;
    if (fin < 200)                              /* 50 mA */
        return "no current rise after the step";
    r->rs = (float)s->du * u / ((float)(s->i2 - s->i1) * i);
    r->rs_step = (float)s->du * u / (fin * i);
    float t20 = crossing(s->log, 0.2f * fin), t80 = crossing(s->log, 0.8f * fin);
    if (t20 < 0 || t80 <= t20)
        return "no exponential rise in the log";
    r->tau = (t80 - t20) * (float)FOC_TS / LN4;
    r->ld = r->rs * r->tau;
    return 0;
}
