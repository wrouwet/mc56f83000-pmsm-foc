/* UART reports of the motor data, the gains and identification (commands
 * p and i). Main loop only: linked in flash, not in program RAM. */
#ifndef PARAMS_CMD_H
#define PARAMS_CMD_H
#include <stdint.h>
#include "motor_params.h"
#include "ident.h"

void params_print(const motor_t *m, const foc_gains_t *g);
/* Ke from the observer's back-EMF (Q15 of FOC_U_SCALE) at hz electrical. */
void params_print_ke(int16_t ed, int16_t hz);
/* After an identification run (done: 1 measured, -1 unusable, -2 fault):
 * report, and if the values are within half to twice the defaults (Lq
 * from the default Lq / Ld ratio), update m and g. */
void params_ident_report(const ident_t *s, int16_t done, motor_t *m, const tuning_t *t,
                         foc_gains_t *g);
#endif
