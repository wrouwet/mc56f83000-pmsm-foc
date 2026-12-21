/* Gains from motor data and tuning, once at start-up or after the motor
 * data change (identification): the formulas the #define block of foc.c
 * used to fold at compile time, in software float. Never in the fast loop. */
#include "motor_params.h"
#include "foc.h"

#define PI_F    3.14159265f

/* Linix 45ZWN24-40 */
const motor_t MOTOR_LINIX_45ZWN24_40 = {
    .rs = 0.55f, .ld = 0.000403f, .lq = 0.000512f, .ke = 0.0154f, .pole_pairs = 2,
};

const tuning_t TUNING_DEFAULT = {
    .f_current_hz = 288, .f_observer_hz = 300, .f_track_hz = 70,
    .i_align = 1.0f, .i_start = 1.2f,
    /* The observer holds this motor down to 15 Hz el (1.35 V); the noise
     * of its speed estimate grows below 30 Hz. 2.5 V: 26 Hz with the
     * datasheet's Ke, 28 Hz with the measured 14.4 mV s/rad. */
    .e_merge = 2.5f,
    .iq_max = 2.0f,
    /* Braking (regenerative) current limit: the 24 V adapter can't take
     * energy back, so hard braking pumps up the DC bus, the adapter drops
     * out and the bus collapses (the undervoltage faults at the 120 -> 40 Hz
     * demo step). Decelerations are left mostly to friction and the load. */
    .iq_regen = 0.3f,
    .kp_speed = 0.01f, .ki_speed = 0.0005f,
    /* zeta = 1 and a plain PI to start from: with the speed estimate's lag
     * that overshoots about 27 %; the autotuner finds ki_ratio and
     * sp_weight for os_max. */
    .f_speed_hz = 10, .ki_ratio = 1, .sp_weight = 1, .os_max = 10,
    /* 2 V at 5 kHz: 0.33 A p-p of ripple at 0.8 mH (saliency test) */
    .u_hfi = 2.0f, .hfi_hz = 20, .i_pol = 1.0f,
    /* I/f up to 1 Hz el (30 rpm), 1 A: the rotor follows the current like a
     * stepper; the demo's 2 Hz crawl stays closed loop (cogging learning) */
    .if_hz = 1, .i_if = 1.0f,
};

int16_t speed_zf(int32_t kp, int32_t ki)
{
    /* ki is per ms in 1/256: the zero is at ki / (256 kp) rad per ms. */
    if (kp <= 0)
        return 0;
    int32_t zf = ki * 128 / kp;
    return (int16_t)(zf > 16384 ? 16384 : zf);
}

float merge_hz(const motor_t *m, const tuning_t *t)
{
    float hz = t->e_merge / (2 * PI_F * m->ke);
    return hz < MERGE_MIN_HZ ? MERGE_MIN_HZ : hz > MERGE_MAX_HZ ? MERGE_MAX_HZ : hz;
}

static const char *err;

/* Round to int16 (x scaled already); out of range sets the error. */
static int16_t q(float x, const char *name)
{
    float v = x + (x < 0 ? -0.5f : 0.5f);
    if (v >= 32768.0f || v <= -32769.0f) {
        if (!err)
            err = name;
        return 0;
    }
    return (int16_t)v;
}

const char *foc_gains_compute(foc_gains_t *g, const motor_t *m, const tuning_t *t)
{
    const float ki2u = (float)(FOC_I_SCALE / FOC_U_SCALE);
    const float ts = (float)FOC_TS;
    const float w_s = 2 * PI_F * (float)FOC_F_SCALE;
    const float wc = 2 * PI_F * t->f_current_hz;
    const float wo = 2 * PI_F * t->f_observer_hz;
    const float wt = 2 * PI_F * t->f_track_hz;
    const float i_q15 = 32768.0f / (float)FOC_I_SCALE;

    err = 0;
    if (!(m->rs > 0) || !(m->ld > 0) || !(m->lq > 0))
        return "motor data";
    if (!(t->f_observer_hz < 0.1f / ts) || !(t->f_track_hz < t->f_observer_hz))
        return "observer bandwidths";
    /* Current PIs, zeta = 1 (kp = 2 wc L - R, ki = wc^2 L Ts). */
    if (2 * wc * m->ld < m->rs || 2 * wc * m->lq < m->rs)
        return "kp_d / kp_q negative";
    g->kp_d = q((2 * wc * m->ld - m->rs) * ki2u * 32768, "kp_d");
    g->ki_d = q(wc * wc * m->ld * ts * ki2u * 32768, "ki_d");
    g->kp_q = q((2 * wc * m->lq - m->rs) * ki2u * 32768, "kp_q");
    g->ki_q = q(wc * wc * m->lq * ts * ki2u * 32768, "ki_q");
    /* Back-EMF observer: current model error PI, zeta = 1. */
    g->kp_od = q(2 * wo * m->ld * ki2u * 32768, "kp_od");
    g->ki_od = q(wo * wo * m->ld * ts * ki2u * 32768, "ki_od");
    g->kp_oq = q(2 * wo * m->lq * ki2u * 32768, "kp_oq");
    g->ki_oq = q(wo * wo * m->lq * ts * ki2u * 32768, "ki_oq");
    g->g_d = q(ts / m->ld / ki2u * 4096, "g_d");
    g->g_q = q(ts / m->lq / ki2u * 4096, "g_q");
    g->r_s = q(m->rs * ki2u * 32768, "r_s");
    g->wl_d = q(w_s * m->ld * ki2u * 32768, "wl_d");
    g->wl_q = q(w_s * m->lq * ki2u * 32768, "wl_q");
    /* Tracking observer: angle error (Q15 of 1 rad) to speed. */
    g->kp_t = q(2 * wt / w_s * 32768, "kp_t");
    g->ki_t = q(wt * wt * ts / w_s * 32768, "ki_t");
    /* Start-up and speed loop */
    g->i_align = q(t->i_align * i_q15, "i_align");
    g->i_start = q(t->i_start * i_q15, "i_start");
    g->iq_max = q(t->iq_max * i_q15, "iq_max");
    g->iq_regen = q(t->iq_regen * i_q15, "iq_regen");
    g->kp_speed = (int32_t)(t->kp_speed * i_q15);
    g->ki_speed = (int32_t)(t->ki_speed * i_q15 * 256);
    g->spd_zf = speed_zf(g->kp_speed, g->ki_speed);
    if (!(t->sp_weight >= 0) || !(t->sp_weight <= 1))
        return "sp_weight";
    g->spd_b = (int16_t)(t->sp_weight * 256 + 0.5f);
    if (!(m->ke > 0) || !(t->e_merge > 0))
        return "e_merge / Ke";
    g->merge_hz = q(merge_hz(m, t), "merge_hz");
    g->hf_u = q(t->u_hfi / (float)FOC_U_SCALE * 32768, "hf_u");
    /* Square-wave injection along the estimate: the change across it over
     * the change along it is (Lq - Ld) / (Lq + Ld) sin 2 dtheta. */
    g->hf_k = m->lq > m->ld * 1.1f ? q((m->lq + m->ld) / (2 * (m->lq - m->ld)) * 4096, "hf_k") : 0;
    g->hf_on_hz = g->hf_k && t->hfi_hz > 0 ? q(0.75f * t->hfi_hz, "hf_on_hz") : 0;
    g->hf_off_hz = g->hf_k && t->hfi_hz > 0 ? q(1.25f * t->hfi_hz, "hf_off_hz") : 0;
    g->i_pol = q(t->i_pol * i_q15, "i_pol");
    g->if_on = g->hf_on_hz && t->if_hz > 0 ? (int32_t)(t->if_hz * 65536 + 0.5f) : 0;
    g->if_off = g->if_on ? (int32_t)(1.5f * t->if_hz * 65536 + 0.5f) : 0;
    g->i_if = q(t->i_if * i_q15, "i_if");
    return err;
}
