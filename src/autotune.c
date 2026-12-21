/* Speed loop autotuning: scoring the probes and a compass search over
 * (ki_ratio, b). Main loop only (software float): linked in flash. */
#include "autotune.h"

#define AT_DEADBAND     0.3f        /* Hz: what the period average leaves of the ripple */
#define AT_GAIN         0.97f       /* a move needs a 3 % better score (noise) */
#define AT_R_MIN        0.2f
#define AT_R_MAX        1.5f
#define AT_B_MIN        0.4f
#define AT_B_MAX        1.0f
#define AT_DR_END       0.05f       /* converged below this ki_ratio step */

static float absf(float x)
{
    return x < 0 ? -x : x;
}

/* ITAE of one segment [a, b) of the log towards t (from fr), per second
 * squared and Hz; the overshoot past t to *os (Hz). */
static float segment(const spdtest_t *s, uint16_t a, uint16_t b, float t, float fr, float *os)
{
    const float q = (float)FOC_F_SCALE / 32768;
    float hz = absf(t);
    uint16_t m = (uint16_t)(1000.0f / (hz < 20 ? 20 : hz) + 0.5f), h = m / 2;
    /* centred moving average over m samples, clipped to the segment */
    uint16_t lo = a, hi = a;
    int32_t sum = 0;
    float c = 0, over = 0, sg = t > fr ? 1.0f : -1.0f;
    for (uint16_t k = a; k < b; k++) {
        uint16_t want_lo = k >= a + h ? k - h : a;
        uint16_t want_hi = want_lo + m > b ? b : (uint16_t)(want_lo + m);
        while (hi < want_hi)
            sum += s->w[hi++];
        while (lo < want_lo)
            sum -= s->w[lo++];
        float w = (float)sum / (float)(hi - lo) * q;
        float e = absf(w - t) - AT_DEADBAND;
        if (e > 0)
            c += (float)(k - a) * e;
        if (sg * (w - t) > over)
            over = sg * (w - t);
    }
    *os = over;
    return c * 1e-6f;               /* ms * ms */
}

void tune_probe(spdtest_t *s, int16_t base, int16_t top)
{
    int16_t mag = base < 0 ? (int16_t)-base : base;
    int16_t step = mag + AT_STEP <= top ? AT_STEP : -AT_STEP;
    spdtest_start(s, base, (int16_t)(base < 0 ? base - step : base + step));
    int16_t d = (int16_t)(AT_DIST * 32768.0f / (float)FOC_I_SCALE);
    s->dist = base < 0 ? d : (int16_t)-d;
}

float tune_score(const spdtest_t *s, float *os)
{
    const float q = (float)FOC_F_SCALE / 32768;
    float t0 = s->s0, t1 = s->s1, step = absf(t1 - t0), o1, o2;
    /* the speed reached the step's level before the step back? */
    float w = 0;
    for (uint16_t k = SPD_PRE + SPD_HOLD - 50; k < SPD_PRE + SPD_HOLD; k++)
        w += s->w[k];
    if (absf(w / 50 * q - t1) > 0.3f * step)
        return -1;
    uint16_t end = s->dist ? SPD_DIST : SPD_N;
    float c = segment(s, SPD_PRE, SPD_PRE + SPD_HOLD, t1, t0, &o1)
            + segment(s, SPD_PRE + SPD_HOLD, end, t0, t1, &o2);
    if (s->dist) {
        float o3;
        c += segment(s, SPD_DIST, SPD_N, t0, t1, &o3);
    }
    *os = (o1 > o2 ? o1 : o2) / step * 100;
    return c / step;
}

void tune_init(autotune_t *a, float ki_ratio, float b)
{
    a->state = AT_OFF;
    a->r = a->cr = ki_ratio;
    a->b = a->cb = b;
    a->probes = a->rejected = 0;
    a->band[0] = a->band[1] = a->band[2] = 0;
    a->last = a->last_os = 0;
}

void tune_start(autotune_t *a)
{
    a->state = AT_RUN;
    a->cr = a->r;
    a->cb = a->b;
    a->cn = 0;
    a->dr = 0.2f;
    a->db = 0.15f;
    a->dir = 0;
    a->acc = 0;
    a->n = 0;
}

static float clamp(float x, float lo, float hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

/* The next candidate from dir on: a neighbour of the centre, or, after
 * all four, smaller steps (and the centre measured again), or done. */
static void next(autotune_t *a)
{
    for (;;) {
        if (a->dir == 0) {
            a->r = a->cr;
            a->b = a->cb;
            return;
        }
        if (a->dir > 4) {
            a->dr *= 0.5f;
            a->db *= 0.5f;
            a->dir = 0;
            if (a->dr < AT_DR_END) {
                a->state = AT_DONE;
                a->r = a->cr;
                a->b = a->cb;
                return;
            }
            continue;
        }
        float r = a->cr, b = a->cb;
        switch (a->dir) {
        case 1: r = clamp(r - a->dr, AT_R_MIN, AT_R_MAX); break;
        case 2: r = clamp(r + a->dr, AT_R_MIN, AT_R_MAX); break;
        case 3: b = clamp(b - a->db, AT_B_MIN, AT_B_MAX); break;
        default: b = clamp(b + a->db, AT_B_MIN, AT_B_MAX); break;
        }
        if (r != a->cr || b != a->cb) {
            a->r = r;
            a->b = b;
            return;
        }
        a->dir++;                   /* clamped onto the centre: skip */
    }
}

int tune_result(autotune_t *a, const spdtest_t *s, float os_max)
{
    float os, c = tune_score(s, &os);
    int16_t hz = s->s0 < 0 ? (int16_t)-s->s0 : s->s0;
    a->probes++;
    a->band[hz < 60 ? 0 : hz <= 90 ? 1 : 2]++;
    if (c < 0) {
        a->rejected++;
        return 0;
    }
    a->last_os = os;
    if (os > os_max) {
        float x = (os - os_max) * 0.1f;
        c *= 1 + x * x;
    }
    a->last = c;
    if (a->state != AT_RUN)
        return 0;
    a->acc += c;
    if (++a->n < AT_PER)
        return 0;
    c = a->acc / a->n;
    a->acc = 0;
    a->n = 0;
    if (a->dir == 0) {
        /* the centre: averaged with its earlier measurements */
        a->cc = a->cn ? (a->cc * a->cn + c) / (a->cn + 1) : c;
        a->cn++;
        a->dir = 1;
    } else if (c < AT_GAIN * a->cc) {
        a->cr = a->r;               /* better: the new centre, poll around it */
        a->cb = a->b;
        a->cc = c;
        a->cn = 1;
        a->dir = 1;
    } else {
        a->dir++;
    }
    float r = a->r, b = a->b;
    next(a);
    return r != a->r || b != a->b;
}
