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
    if (!(r.rs > 0.5f * d->rs && r.rs < 2 * d->rs && r.ld > 0.5f * d->ld && r.ld < 2 * d->ld)) {
        printf("ident: outside half to twice the defaults; motor data unchanged\n");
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
