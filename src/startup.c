/* Start-up parameters from the live model (startup.h). Main loop only
 * (software float): linked in flash. */
#include "startup.h"
#include "foc.h"

#define ST_MARGIN       3.0f        /* start current per A of expected load */
#define ST_MIN          0.15f       /* start current at least this part of iq_max */
#define ST_RAISE        1.5f        /* after a failed start */

void st_init(startup_t *s, const tuning_t *t)
{
    s->i_start = t->i_start;
    s->i_floor = 0;
    s->load = 0;
    s->starts = s->fails = 0;
}

void st_update(startup_t *s, const jlive_t *j, const motor_t *m, const tuning_t *t,
               foc_gains_t *g)
{
    g->merge_hz = (int16_t)(merge_hz(m, t) + 0.5f);
    /* The load where the observer takes over, while the ramp accelerates. */
    s->load = jl_load(j, (float)(g->merge_hz + 5), (float)FOC_RAMP_HZ_PER_S);
    float i = t->i_start;
    if (s->load > 0) {
        i = ST_MARGIN * s->load;
        if (i < ST_MIN * t->iq_max)
            i = ST_MIN * t->iq_max;
    }
    if (i < s->i_floor)
        i = s->i_floor;
    if (i > t->iq_max)
        i = t->iq_max;
    s->i_start = i;
    const float q = 32768.0f / (float)FOC_I_SCALE;
    g->i_start = g->i_align = (int16_t)(i * q + 0.5f);
}

void st_result(startup_t *s, int ok, const tuning_t *t)
{
    if (ok) {
        s->starts++;
        return;
    }
    s->fails++;
    s->i_floor = s->i_start * ST_RAISE;
    if (s->i_floor > t->iq_max)
        s->i_floor = t->iq_max;
}
