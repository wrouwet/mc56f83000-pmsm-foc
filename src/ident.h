/* Rs and Ld identification at standstill (command i): the rotor held on
 * the d axis, the current loops of FOC_BENCH running. */
#ifndef IDENT_H
#define IDENT_H
#include <stdint.h>
#include "foc.h"

#define IDENT_NLOG      64          /* d current after the voltage step, 6.4 ms */

typedef struct {
    uint16_t step, tick;
    int16_t i1_ref, i2_ref;         /* the two d currents (Q15 of FOC_I_SCALE) */
    int32_t sum_u, sum_i;
    int16_t u1, i1, u2, i2;         /* the two Rs operating points (averages) */
    int16_t ibase;                  /* d current before the voltage step */
    int16_t du;                     /* the voltage step, u2 - u1 */
    int16_t log[IDENT_NLOG];        /* d current - ibase, one per tick */
} ident_t;

typedef struct {
    float rs;                       /* ohm, from the two current levels */
    float ld;                       /* H, Rs times the step's time constant */
    float rs_step;                  /* ohm, step / final current (a cross-check) */
    float tau;                      /* s */
} ident_result_t;

void ident_start(ident_t *s, int16_t i1_ref, int16_t i2_ref);
/* In the fast loop after foc_update, in state ST_IDENT: 0 while running,
 * 1 when the measurements are done, -1 if they can't be used. Integer
 * only; the outputs are the caller's to switch off. */
int ident_step(ident_t *s, foc_t *f);
/* In the main loop after ident_step returned 1: 0, or what went wrong. */
const char *ident_result(const ident_t *s, ident_result_t *r);
#endif
