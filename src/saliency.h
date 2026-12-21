/* Saliency at standstill (command h): the inductance against the angle,
 * L(theta), with the rotor held on the d axis. A +-U square wave at half
 * the PWM rate along theta; the current changes by U Ts / L(theta) per
 * period. A salient motor gives L = L0 - L2 cos 2 theta (Ld = L0 - L2 on
 * the rotor's d axis, Lq = L0 + L2): what high-frequency injection needs
 * to see the angle at low speed. The cos theta part (the magnet's
 * saturation of the iron) tells north from south. */
#ifndef SALIENCY_H
#define SALIENCY_H
#include <stdint.h>
#include "foc.h"

#define SAL_NANG        36          /* angles, 10 degrees apart */
#define SAL_N           64          /* ticks per angle */
#define SAL_SKIP        4           /* of them, after the angle changes */

#define SAL_NOFF        5           /* HFI tracking test: start offsets */
#define SAL_NLOG        60          /* angle logged every 5 ms */
#define SAL_POL_T       50          /* ticks per polarity pulse: short, the rotor */
#define SAL_POL_N       30          /* doesn't move; the last N summed */
#define SAL_POL_P       8           /* pulses, alternating +i, -i */

typedef struct {
    uint16_t mode;                  /* 0: L(theta), 1: HFI tracking test */
    uint16_t off;                   /* tracking test: the offset in use */
    uint16_t pol_run;               /* polarity runs: estimate from 0, then 180 deg off */
    int16_t i_pol;                  /* the polarity pulses' d current */
    int32_t pol[2][2];              /* sum |hd| at +i, at -i */
    int16_t pol_end[2];             /* estimate - alignment at the end, Q15 of pi */
    int16_t log[SAL_NOFF][SAL_NLOG];   /* tracking test: estimate - alignment, Q15 of pi */
    uint16_t step, tick, ang;
    uint16_t al_ang;                /* alignment angle, in SAL_NANG steps */
    int16_t i_al, u;                /* alignment current, injection voltage (Q15) */
    int16_t d_prev, q_prev;
    int32_t sd[SAL_NANG];           /* sum |delta i| along theta */
    int32_t sq[SAL_NANG];           /* sum of delta i across theta, signed by the one along */
} sal_t;

typedef struct {
    float l[SAL_NANG];              /* H */
    float x[SAL_NANG];              /* cross / along */
    float l0;                       /* mean (H) */
    float c1, s1, c2, s2;           /* the cos / sin theta and 2 theta parts (H) */
    float ld, lq;                   /* H */
    float theta_d;                  /* the rotor's d axis, 0 .. 180 degrees el (or 180 more) */
} sal_result_t;

void sal_start(sal_t *s, int16_t i_align, int16_t u, uint16_t al_ang);
/* HFI tracking test: the rotor aligned at al_ang, then the estimate
 * started SAL_NOFF times from an offset (sal_offset_deg) with the injection
 * and HFI tracking on, zero current; the estimate logged for 0.3 s each. */
void sal_track_start(sal_t *s, int16_t i_align, uint16_t al_ang, int16_t i_pol);
extern const int16_t sal_offset_deg[SAL_NOFF];
/* Fast loop after foc_update (FOC_BENCH, state ST_IDENT): 0 running, 1 done. */
int sal_step(sal_t *s, foc_t *f);
/* Main loop. 0, or what went wrong. */
const char *sal_result(const sal_t *s, sal_result_t *r);
#endif
