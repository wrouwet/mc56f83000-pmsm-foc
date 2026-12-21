/* UART reports of the motor data, the gains and identification (commands
 * p and i). Main loop only: linked in flash, not in program RAM. */
#ifndef PARAMS_CMD_H
#define PARAMS_CMD_H
#include <stdint.h>
#include "motor_params.h"
#include "ident.h"
#include "inertia.h"
#include "autotune.h"
#include "startup.h"
#include "saliency.h"

void params_print(const motor_t *m, const foc_gains_t *g);
/* Ke from the observer's back-EMF (Q15 of FOC_U_SCALE) at hz electrical. */
void params_print_ke(int16_t ed, int16_t hz);
/* After an identification run (done: 1 measured, -1 unusable, -2 fault):
 * report, and if the values are within a quarter to four times the defaults (Lq
 * from the default Lq / Ld ratio), update m and g. */
void params_ident_report(const ident_t *s, int16_t done, motor_t *m, const tuning_t *t,
                         foc_gains_t *g);
/* After a speed step test: print the log and the step's inertia estimate. */
void params_spd_report(const spdtest_t *s, const motor_t *m);
/* The live inertia estimate (adapt: the speed gains may follow it). */
void params_print_jlive(const jlive_t *j, const motor_t *m, int adapt);
/* The autotuner: its state, the parameters in use and the last probe. */
void params_print_autotune(const autotune_t *a, float os_max);
/* The start-up parameters in use (merge_hz: the switch-over speed). */
void params_print_startup(const startup_t *s, int16_t merge_hz);
/* After the saliency test (done: 1 measured, -2 fault): the raw sums and
 * L(theta), Ld, Lq; the measured Lq / Ld applied to m (Lq from the
 * identified Ld) and g: the q current loop and HFI (on above 1.1). */
void params_sal_report(const sal_t *s, int16_t done, motor_t *m, const tuning_t *t,
                       foc_gains_t *g);
/* After the HFI tracking test: the logged estimate per start offset. */
void params_hfi_report(const sal_t *s, int16_t done);
/* HFI's learned error map (cos / sin 2, 4 theta, Q15 rad), n samples. */
void params_print_hfimap(const int16_t hc[4], uint32_t n);
/* The cogging feedforward (q current for cos / sin 6, 12 theta), n samples. */
void params_print_cogging(const int16_t cf[4], uint32_t n);
/* Rs tracking: the last probe (0: none), Rs in use, at commissioning, probes used. */
void params_print_rs(float probe, float rs, float rs0, uint16_t n);
#endif
