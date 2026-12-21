/* Host check: foc_gains_compute with the default motor and tuning gives
 * the values the compile-time #define block of foc.c gave (copied here as
 * the reference), within 1 LSB (float here, double in the macros).
 *   make test-host */
#include <stdio.h>
#include <stdlib.h>
#include "motor_params.h"
#include "foc.h"

#define RS      0.55
#define LD      0.000403
#define LQ      0.000512
#define PI_F    3.14159265358979
#define KI2U    (FOC_I_SCALE / FOC_U_SCALE)
#define W_S     (2 * PI_F * FOC_F_SCALE)
#define Q15F(x) ((int16_t)((x) * 32768.0 + 0.5))
#define AMPS(a) Q15F((a) / FOC_I_SCALE)
#define WC      (2 * PI_F * 288)
#define WO      (2 * PI_F * 300)
#define WT      (2 * PI_F * 70)

static int bad;

static void cmp(const char *name, long got, long want)
{
    long d = labs(got - want);
    printf("%-9s %7ld %7ld%s\n", name, got, want, d > 1 ? "  MISMATCH" : d ? "  (1 LSB)" : "");
    if (d > 1)
        bad = 1;
}

int main(void)
{
    foc_gains_t g;
    const char *e = foc_gains_compute(&g, &MOTOR_LINIX_45ZWN24_40, &TUNING_DEFAULT);
    if (e) {
        printf("foc_gains_compute: %s\n", e);
        return 1;
    }
    cmp("kp_d", g.kp_d, Q15F((2 * WC * LD - RS) * KI2U));
    cmp("ki_d", g.ki_d, Q15F(WC * WC * LD * FOC_TS * KI2U));
    cmp("kp_q", g.kp_q, Q15F((2 * WC * LQ - RS) * KI2U));
    cmp("ki_q", g.ki_q, Q15F(WC * WC * LQ * FOC_TS * KI2U));
    cmp("kp_od", g.kp_od, Q15F(2 * WO * LD * KI2U));
    cmp("ki_od", g.ki_od, Q15F(WO * WO * LD * FOC_TS * KI2U));
    cmp("kp_oq", g.kp_oq, Q15F(2 * WO * LQ * KI2U));
    cmp("ki_oq", g.ki_oq, Q15F(WO * WO * LQ * FOC_TS * KI2U));
    cmp("g_d", g.g_d, (int16_t)(FOC_TS / LD / KI2U * 4096 + 0.5));
    cmp("g_q", g.g_q, (int16_t)(FOC_TS / LQ / KI2U * 4096 + 0.5));
    cmp("r_s", g.r_s, Q15F(RS * KI2U));
    cmp("wl_d", g.wl_d, Q15F(W_S * LD * KI2U));
    cmp("wl_q", g.wl_q, Q15F(W_S * LQ * KI2U));
    cmp("kp_t", g.kp_t, Q15F(2 * WT / W_S));
    cmp("ki_t", g.ki_t, Q15F(WT * WT * FOC_TS / W_S));
    cmp("i_align", g.i_align, AMPS(1.0));
    cmp("i_start", g.i_start, AMPS(1.2));
    cmp("iq_max", g.iq_max, AMPS(2.0));
    cmp("iq_regen", g.iq_regen, AMPS(0.3));
    cmp("kp_speed", g.kp_speed, (int32_t)(0.01 / FOC_I_SCALE * 32768));
    cmp("ki_speed", g.ki_speed, (int32_t)(0.0005 / FOC_I_SCALE * 32768 * 256));
    cmp("merge_hz", g.merge_hz, 26);    /* 2.5 V at the datasheet's Ke (was a fixed 40) */
    printf(bad ? "FAIL\n" : "ok\n");
    return bad;
}
