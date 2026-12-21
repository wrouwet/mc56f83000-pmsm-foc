/* UART reports of the motor data, the gains and identification (commands
 * p and i), in software float. Main loop only: linked in flash. */
#include "params_cmd.h"
#include "board.h"
#include "foc.h"

/* x with dec decimals (no %f in this printf). */
static void print_f(float x, uint16_t dec)
{
    int32_t m = 1;
    for (uint16_t k = 0; k < dec; k++)
        m *= 10;
    int32_t v = (int32_t)(x * m + (x < 0 ? -0.5f : 0.5f));
    if (v < 0) {
        printf("-");
        v = -v;
    }
    printf("%ld", (long)(v / m));
    if (dec) {
        printf(".");
        for (int32_t d = m / 10, r = v % m; d; d /= 10) {
            printf("%ld", (long)(r / d));
            r %= d;
        }
    }
}

void params_print(const motor_t *m, const foc_gains_t *g)
{
    printf("motor: Rs ");
    print_f(m->rs, 3);
    printf(" ohm, Ld ");
    print_f(m->ld * 1000, 3);
    printf(" mH, Lq ");
    print_f(m->lq * 1000, 3);
    printf(" mH, Ke ");
    print_f(m->ke * 1000, 2);
    printf(" mV s/rad, %u pole pairs\n", m->pole_pairs);
    printf("gains: kp_d %d ki_d %d kp_q %d ki_q %d | obs %d %d %d %d g %d %d r_s %d wl %d %d"
           " | track %d %d | speed %ld %ld\n", g->kp_d, g->ki_d, g->kp_q, g->ki_q,
           g->kp_od, g->ki_od, g->kp_oq, g->ki_oq, g->g_d, g->g_q, g->r_s,
           g->wl_d, g->wl_q, g->kp_t, g->ki_t, (long)g->kp_speed, (long)g->ki_speed);
}

void params_print_ke(int16_t ed, int16_t hz)
{
    float ke = (float)ed * (float)FOC_U_SCALE / 32768 / (2 * 3.14159265f * (float)hz);
    printf("Ke from the observer at %d Hz: ", hz);
    print_f((ke < 0 ? -ke : ke) * 1000, 2);
    printf(" mV s/rad\n");
}

void params_ident_report(const ident_t *s, int16_t done, motor_t *m, const tuning_t *t,
                         foc_gains_t *g)
{
    ident_result_t r;
    const motor_t *d = &MOTOR_LINIX_45ZWN24_40;
    const char *e = done == -2 ? "fault" : done < 0 ? "the two current levels are too close" : ident_result(s, &r);
    if (done != -2) {
        printf("IDENT u1 %d i1 %d u2 %d i2 %d du %d ibase %d log", s->u1, s->i1, s->u2, s->i2,
               s->du, s->ibase);
        for (uint16_t j = 0; j < IDENT_NLOG; j++)
            printf(" %d", s->log[j]);
        printf("\n");
    }
    if (e) {
        printf("ident failed: %s; motor data unchanged\n", e);
        return;
    }
    float lq = r.ld * (d->lq / d->ld);
    printf("ident: Rs ");
    print_f(r.rs, 3);
    printf(" ohm (step: ");
    print_f(r.rs_step, 3);
    printf("), tau ");
    print_f(r.tau * 1000, 3);
    printf(" ms, Ld ");
    print_f(r.ld * 1000, 3);
    printf(" mH, Lq assumed ");
    print_f(lq * 1000, 3);
    printf(" mH\n");
    if (!(r.rs > 0.25f * d->rs && r.rs < 4 * d->rs && r.ld > 0.25f * d->ld && r.ld < 4 * d->ld)) {
        printf("ident: outside a quarter to four times the defaults; motor data unchanged\n");
        return;
    }
    motor_t mn = *m;
    foc_gains_t gn;
    mn.rs = r.rs;
    mn.ld = r.ld;
    mn.lq = lq;
    e = foc_gains_compute(&gn, &mn, t);
    if (e) {
        printf("ident: gains out of range (%s); motor data unchanged\n", e);
        return;
    }
    *m = mn;
    *g = gn;
    printf("ident: applied (until reset)\n");
    params_print(m, g);
}

void params_print_jlive(const jlive_t *j, const motor_t *m, int adapt)
{
    /* theta[0] in A per kHz/s = mA per Hz/s */
    printf("live inertia: a ");
    print_f(j->theta[0], 4);
    printf(" mA per Hz/s, friction ");
    print_f(j->theta[1] * 1000, 1);
    printf(" mA + ");
    print_f(j->theta[2] * 1000, 1);
    printf(" mA per 100 Hz | %lu updates, %lu excited, %u lost | J ", (unsigned long)j->updates,
           (unsigned long)j->excited, j->overflows);
    print_f(jl_inertia(j, m) * 1e6f, 3);
    printf(" x 10^-6 kg m^2 (%s)\n", !adapt ? "adaptation off" : j->a_used ? "speed gains from it" : "not valid yet");
}

void params_print_autotune(const autotune_t *a, float os_max)
{
    static const char *const st[] = {"off", "searching", "done"};
    printf("autotune %s: ki_ratio ", st[a->state]);
    print_f(a->r, 2);
    printf(" b ");
    print_f(a->b, 2);
    printf(" | best ");
    print_f(a->cr, 2);
    printf(" ");
    print_f(a->cb, 2);
    printf(" score ");
    print_f(a->cc * 1000, 2);
    printf(" | last probe ");
    print_f(a->last * 1000, 2);
    printf(" overshoot ");
    print_f(a->last_os, 1);
    printf(" %% (limit ");
    print_f(os_max, 0);
    printf(" %%) | %u probes (30-60 / 60-90 / 90-120 Hz: %u %u %u), %u rejected\n", a->probes,
           a->band[0], a->band[1], a->band[2], a->rejected);
}

void params_print_startup(const startup_t *s, int16_t merge_hz)
{
    printf("start: current ");
    print_f(s->i_start, 2);
    printf(" A (%s", s->load > 0 ? "from the load " : "default");
    if (s->load > 0)
        print_f(s->load, 3);
    printf("%s, floor ", s->load > 0 ? " A" : "");
    print_f(s->i_floor, 2);
    printf(" A) | switch-over %d Hz | %u starts, %u failed\n", merge_hz, s->starts, s->fails);
}

void params_sal_report(const sal_t *s, int16_t done, motor_t *m, const tuning_t *t,
                       foc_gains_t *g)
{
    sal_result_t r;
    if (done == -2) {
        printf("saliency: fault\n");
        return;
    }
    printf("SAL %d %d %d %d", s->u, SAL_NANG, SAL_N, SAL_SKIP);
    for (uint16_t k = 0; k < SAL_NANG; k++)
        printf(" %ld %ld", (long)s->sd[k], (long)s->sq[k]);
    printf("\n");
    const char *e = sal_result(s, &r);
    if (e) {
        printf("saliency: %s\n", e);
        return;
    }
    printf("saliency L(theta) mH:");
    for (uint16_t k = 0; k < SAL_NANG; k++) {
        printf(" ");
        print_f(r.l[k] * 1000, 3);
    }
    printf("\nsaliency: L0 ");
    print_f(r.l0 * 1000, 3);
    printf(" mH, cos/sin theta ");
    print_f(r.c1 * 1e6f, 1);
    printf(" ");
    print_f(r.s1 * 1e6f, 1);
    printf(" uH, cos/sin 2 theta ");
    print_f(r.c2 * 1e6f, 1);
    printf(" ");
    print_f(r.s2 * 1e6f, 1);
    printf(" uH | Ld ");
    print_f(r.ld * 1000, 3);
    printf(" mH, Lq ");
    print_f(r.lq * 1000, 3);
    printf(" mH, Lq/Ld ");
    print_f(r.lq / r.ld, 3);
    printf(" | rotor d axis at ");
    print_f(r.theta_d, 1);
    printf(" deg el (or 180 more)\n");
    float k = r.lq / r.ld;
    if (!(k >= 1.0f) || !(k <= 3.0f)) {
        printf("saliency: Lq/Ld out of range; motor data unchanged\n");
        return;
    }
    motor_t mn = *m;
    foc_gains_t gn;
    mn.lq = mn.ld * k;
    e = foc_gains_compute(&gn, &mn, t);
    if (e) {
        printf("saliency: gains out of range (%s); motor data unchanged\n", e);
        return;
    }
    *m = mn;
    *g = gn;
    printf("saliency: Lq ");
    print_f(m->lq * 1000, 3);
    printf(" mH applied; start: %s\n", g->hf_on_hz ? "HFI" : "open-loop ramp (too little saliency for HFI)");
}

void params_hfi_report(const sal_t *s, int16_t done)
{
    if (done == -2) {
        printf("HFI test: fault\n");
        return;
    }
    for (uint16_t o = 0; o < SAL_NOFF; o++) {
        printf("HFI %d:", sal_offset_deg[o]);
        for (uint16_t k = 0; k < SAL_NLOG; k++)
            printf(" %d", (int16_t)((int32_t)s->log[o][k] * 180 / 32768));
        printf("\n");
    }
    for (uint16_t r = 0; r < 2; r++) {
        int32_t p = s->pol[r][0], m = s->pol[r][1];
        printf("HFI polarity run %u: estimate at %d deg | sum |hd| +i %ld, -i %ld | (+ - -) / mean ",
               r, (int16_t)((int32_t)s->pol_end[r] * 180 / 32768), (long)p, (long)m);
        print_f((float)(p - m) * 2 / (float)(p + m) * 100, 2);
        printf(" %% -> %s\n", p > m ? "on +d (north)" : "on -d: flip 180");
    }
}

void params_print_hfimap(const int16_t hc[4], uint32_t n)
{
    printf("HFI error map (deg, cos/sin 2, 4 theta):");
    for (uint16_t k = 0; k < 4; k++) {
        printf(" ");
        print_f((float)hc[k] * (180.0f / 3.14159265f / 32768), 2);
    }
    printf(" | %lu samples\n", (unsigned long)n);
}

void params_print_cogging(const int16_t cf[4], uint32_t n)
{
    printf("cogging feedforward (mA, cos/sin 6, 12 theta):");
    for (uint16_t k = 0; k < 4; k++) {
        printf(" ");
        print_f((float)cf[k] * (float)FOC_I_SCALE * 1000 / 32768, 1);
    }
    printf(" | %lu samples\n", (unsigned long)n);
}

void params_print_rs(float probe, float rs, float rs0, uint16_t n)
{
    printf("Rs ");
    print_f(rs, 3);
    printf(" ohm");
    if (probe > 0) {
        printf(" (probe ");
        print_f(probe, 3);
        printf(")");
    }
    if (rs0 > 0) {
        printf(", ");
        print_f((rs / rs0 - 1) * 100, 1);
        printf(" %% since commissioning, ");
        print_f((rs / rs0 - 1) / 0.00393f, 1);
        printf(" K warmer");
    }
    printf(" | %u probes used\n", n);
}

void params_spd_report(const spdtest_t *s, const motor_t *m)
{
    inertia_result_t r;
    printf("SPD %d %d %d %d %d\n", s->s0, s->s1, SPD_PRE, SPD_HOLD, SPD_N);
    printf("SPDW");
    for (uint16_t k = 0; k < SPD_N; k++)
        printf(" %d", s->w[k]);
    printf("\nSPDIQ");
    for (uint16_t k = 0; k < SPD_N; k++)
        printf(" %d", s->iq[k]);
    printf("\nSPD END\n");
    const char *e = inertia_estimate(s, m, &r);
    if (e) {
        printf("step test inertia: %s\n", e);
        return;
    }
    printf("step test inertia: J up ");
    print_f(r.j_up * 1e6f, 3);
    printf(", down ");
    print_f(r.j_down * 1e6f, 3);
    printf(", J ");
    print_f(r.j * 1e6f, 3);
    printf(" x 10^-6 kg m^2\n");
}
