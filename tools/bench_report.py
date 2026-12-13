#!/usr/bin/env python3
"""Turn the firmware's benchmark output (command b on the UART) into the
metrics of TI's application report SPRACL1B, "Quick Response Control of
PMSM Using Fast Current Loop", and compare.

Usage: bench_report.py LOG [LABEL]     LOG = the UART output containing
                                        one BENCH ... BENCH END block (the
                                        last one is used)

Metrics:
- latency: ADC sampling instant (PWM trigger) to PWM update, from the PWM
  counter read right after the update (TI: fclLatencyInMicroSec);
- current-loop bandwidth: frequency where the closed-loop phase lag
  reaches 90 degrees (TI's definition, after GBT 16439-2009 / NEMA ICS 16),
  and the -3 dB frequency;
- open-loop gain crossover and phase margin, from L = T / (1 - T);
- current step: 10-90 % rise time and overshoot."""
import cmath, math, re, sys

PWM_CLOCK = 100e6
TI = [  # SPRACL1B section 8.1 and 11.7
    ("TI TMS320F28379D (200 MHz, CPU+CLA+TMU)", 0.96, 5000, 65),
    ("TI TMS320F280049C (100 MHz)", 1.80, None, None),
]


def parse(path):
    text = open(path, encoding="latin-1").read().replace("\r", "")
    start = text.rfind("BENCH fs")
    end = text.find("BENCH END", start)
    if start < 0 or end < 0:
        sys.exit("no complete BENCH block in " + path)
    block = text[start:end].splitlines()
    m = re.match(r"BENCH fs (\d+) pwm_half (\d+) trigger (-?\d+) latency_counts min (\d+) max (\d+)",
                 block[0])
    fs, pwm_half, trig, lmin, lmax = (int(x) for x in m.groups())
    sfra, step = [], None
    for line in block[1:]:
        p = line.split()
        if p and p[0] == "SFRA":
            f, n, rs, rc, ys, yc = (int(x) for x in p[1:7])
            sfra.append((f, complex(rc, -rs), complex(yc, -ys)))
        elif p and p[0] == "STEP":
            bias, amp, pre = (int(x) for x in p[1:4])
            step = (bias, amp, pre, [int(x) for x in p[4:]])
    return fs, pwm_half, lmin, lmax, sfra, step


def interp_cross(xs, ys, level):
    """First x where y crosses level (linear in log f)."""
    for i in range(1, len(xs)):
        if (ys[i - 1] - level) * (ys[i] - level) <= 0 and ys[i] != ys[i - 1]:
            t = (level - ys[i - 1]) / (ys[i] - ys[i - 1])
            return math.exp(math.log(xs[i - 1]) + t * (math.log(xs[i]) - math.log(xs[i - 1])))
    return None


def main():
    path = sys.argv[1]
    label = sys.argv[2] if len(sys.argv) > 2 else "MC56F83789 (100 MHz)"
    fs, pwm_half, lmin, lmax, sfra, step = parse(path)
    pwm_hz = PWM_CLOCK / (2 * pwm_half)
    out = []
    out.append(f"{label}: PWM {pwm_hz / 1000:g} kHz, current sampling {fs / 1000:g} kHz")
    out.append(f"latency (sampling -> PWM update): {lmin / PWM_CLOCK * 1e6:.2f} .. "
               f"{lmax / PWM_CLOCK * 1e6:.2f} us ({lmin} .. {lmax} cycles)")
    fr, gain, phase, lgain, lphase = [], [], [], [], []
    prev = 0.0
    out.append("")
    out.append("  f [Hz]   |T| [dB]   phase T [deg]   |L| [dB]   phase L [deg]")
    for f, r, y in sfra:
        t = y / r
        ph = math.degrees(cmath.phase(t))
        while ph - prev > 180:
            ph -= 360
        while ph - prev < -180:
            ph += 360
        prev = ph
        l = t / (1 - t)
        lph = math.degrees(cmath.phase(l))
        while lph > 0:
            lph -= 360
        fr.append(f)
        gain.append(20 * math.log10(abs(t)))
        phase.append(ph)
        lgain.append(20 * math.log10(abs(l)))
        lphase.append(lph)
        out.append(f"  {f:6d}   {gain[-1]:8.2f}   {ph:13.1f}   {lgain[-1]:8.2f}   {lph:13.1f}")
    bw90 = interp_cross(fr, phase, -90.0)
    bw3 = interp_cross(fr, gain, -3.0)
    fc = interp_cross(fr, lgain, 0.0)
    pm = None
    if fc:
        for i in range(1, len(fr)):
            if fr[i - 1] <= fc <= fr[i]:
                t = (math.log(fc) - math.log(fr[i - 1])) / (math.log(fr[i]) - math.log(fr[i - 1]))
                pm = 180 + lphase[i - 1] + t * (lphase[i] - lphase[i - 1])
    out.append("")
    out.append(f"closed-loop bandwidth (phase lag 90 deg, TI's definition): "
               f"{f'{bw90:.0f} Hz' if bw90 else 'beyond ' + str(fr[-1]) + ' Hz'}")
    out.append(f"closed-loop -3 dB: {f'{bw3:.0f} Hz' if bw3 else 'beyond ' + str(fr[-1]) + ' Hz'}")
    out.append(f"open-loop gain crossover: {f'{fc:.0f} Hz' if fc else '-'}, phase margin: "
               f"{f'{pm:.0f} deg' if pm is not None else '-'}")
    rise_us = over = None
    if step:
        bias, amp, pre, s = step
        lo, hi = bias, bias + amp
        y = [(v - lo) / (hi - lo) for v in s]
        t10 = next((i for i in range(pre, len(y)) if y[i] >= 0.1), None)
        t90 = next((i for i in range(pre, len(y)) if y[i] >= 0.9), None)
        if t10 is not None and t90 is not None:
            rise_us = (t90 - t10) / fs * 1e6
        over = max(0.0, (max(y[pre:]) - 1) * 100)
        out.append(f"current step {amp / 32768 * 8.25:.2f} A: rise time 10-90 % "
                   f"{f'{rise_us:.0f} us' if rise_us else '-'}, overshoot {over:.1f} %")
    out.append("")
    out.append(f"{'':44s} {'latency':>9s} {'bandwidth':>11s} {'phase margin':>13s}")
    out.append(f"{label:44s} {lmax / PWM_CLOCK * 1e6:7.2f} us "
               f"{(f'{bw90:.0f} Hz' if bw90 else '> ' + str(fr[-1])):>11s} "
               f"{(f'{pm:.0f} deg' if pm is not None else '-'):>13s}")
    for name, lat, bw, ti_pm in TI:
        out.append(f"{name:44s} {lat:7.2f} us {(f'{bw} Hz' if bw else '-'):>11s} "
                   f"{(f'{ti_pm} deg' if ti_pm else '-'):>13s}")
    print("\n".join(out))


if __name__ == "__main__":
    main()
