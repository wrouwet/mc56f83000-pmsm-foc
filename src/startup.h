/* Start-up parameters from what the background has learned: the live
 * model's load current at the switch-over speed (friction, load and the
 * ramp's acceleration, jl_load), with a margin, sets the start and
 * alignment currents. A failed start (no lock, or a stall before the speed loop has
 * run for a second) raises a floor under the start current.
 *
 * The defaults (tuning_t: i_start, i_align) are used until the model is
 * valid; they only have to start the motor once. */
#ifndef STARTUP_H
#define STARTUP_H
#include <stdint.h>
#include "motor_params.h"
#include "inertia.h"

typedef struct {
    float i_start;                  /* A, in use (also the alignment current) */
    float i_floor;                  /* A, raised by failed starts */
    float load;                     /* A expected at the switch-over, 0: unknown */
    uint16_t starts, fails;
} startup_t;

void st_init(startup_t *s, const tuning_t *t);
/* While stopped: the switch-over speed from Ke (merge_hz) and the start
 * current from the live model, into g (merge_hz, i_start, i_align). */
void st_update(startup_t *s, const jlive_t *j, const motor_t *m, const tuning_t *t,
               foc_gains_t *g);
/* After a start: 1 it ran, 0 it failed. */
void st_result(startup_t *s, int ok, const tuning_t *t);
#endif
