/* Speed loop autotuning in the background: while the motor runs at a
 * steady speed, the main loop now and then steps the reference by AT_STEP
 * and back (the step test of inertia.h, 1.5 s), scores the response and
 * searches the two speed PI shape parameters the live inertia estimate
 * leaves open: the integral gain relative to the zeta = 1 design (ki_ratio)
 * and the set-point weight b. kp stays at 2 ws a, so the current noise the
 * speed estimate's ripple causes doesn't change. Both parameters are
 * relative to the inertia, so they stay valid when it changes.
 *
 * Score: the time-weighted absolute speed error (ITAE) of the step up, the
 * step down and the load step (each from its start), per Hz of step, on the speed averaged over one electrical
 * period (which cancels the estimate's ripple at 3 and 6 times the
 * electrical frequency), ignoring AT_DEADBAND; times
 * 1 + ((overshoot - os_max) / 10 %)^2 above the overshoot limit. The ITAE
 * alone favours the most aggressive tuning; the limit makes it "the fastest
 * response within os_max". */
#ifndef AUTOTUNE_H
#define AUTOTUNE_H
#include <stdint.h>
#include "inertia.h"

#define AT_STEP         20          /* Hz el, the probe step (away from zero,
                                     * towards it near the top speed) */
#define AT_DIST         0.15f       /* A, the load step at the end of a probe */
#define AT_PER          2           /* probes averaged per candidate */

enum { AT_OFF, AT_RUN, AT_DONE };

typedef struct {
    uint16_t state;
    float r, b;                     /* in use: ki_ratio, set-point weight */
    float cr, cb, cc;               /* the search centre and its score */
    uint16_t cn;                    /* scores averaged into cc */
    float dr, db;                   /* search steps */
    uint16_t dir;                   /* 0: the centre, 1..4: r-, r+, b-, b+ */
    float acc;                      /* scores of the candidate so far */
    uint16_t n;
    uint16_t probes, rejected;
    uint16_t band[3];               /* probes below 60, 60-90, above 90 Hz */
    float last, last_os;            /* the last probe's score, overshoot (%) */
} autotune_t;

void tune_init(autotune_t *a, float ki_ratio, float b);
/* (Re)start the search from the parameters in use. */
void tune_start(autotune_t *a);
/* Set up a probe at base (Hz el, |base| <= top): the step, and a load
 * step (opposing the rotation) for the end. */
void tune_probe(spdtest_t *s, int16_t base, int16_t top);
/* After a probe: score it and move the search on. Returns 1 when the
 * parameters in use changed. */
int tune_result(autotune_t *a, const spdtest_t *s, float os_max);
/* Score of a step test (see above); overshoot in % to *os. Negative: the
 * response is unusable (the speed didn't follow). */
float tune_score(const spdtest_t *s, float *os);
#endif
