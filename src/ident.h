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

/* Rs while running (rsp_*): at a steady speed on the back-EMF, the d
 * current to i1, then i2 (same sign: the inverter's dead-time voltage
 * cancels, as at standstill), RSP_T ticks each, ud and id averaged over
 * the last RSP_AVG of each; Rs = (ud2 - ud1) / (id2 - id1). The q
 * current and speed stay (a d current makes no torque but the little
 * reluctance torque), so does -w Lq iq in ud. */
#define RSP_T           1500        /* 150 ms per level */
#define RSP_AVG         500

typedef struct {
    uint16_t tick;
    int16_t i1_ref, i2_ref;
    int32_t su, si;
    int16_t u1, i1, u2, i2;
} rsp_t;

void rsp_start(rsp_t *s, int16_t i1_ref, int16_t i2_ref);
/* Fast loop after foc_update (sets id_ref for the next sample): 1 when done. */
int rsp_tick(rsp_t *s, foc_t *f);
/* Main loop: ohm, or 0 if the currents weren't apart. */
float rsp_result(const rsp_t *s);

void ident_start(ident_t *s, int16_t i1_ref, int16_t i2_ref);
/* In the fast loop after foc_update, in state ST_IDENT: 0 while running,
 * 1 when the measurements are done, -1 if they can't be used. Integer
 * only; the outputs are the caller's to switch off. */
int ident_step(ident_t *s, foc_t *f);
/* In the main loop after ident_step returned 1: 0, or what went wrong. */
const char *ident_result(const ident_t *s, ident_result_t *r);
#endif
