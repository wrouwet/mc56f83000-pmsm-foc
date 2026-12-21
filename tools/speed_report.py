#!/usr/bin/env python3
"""Speed step metrics from the firmware's step test (command w).

Reads the last SPD ... SPD END block of a UART log and prints, for the
step up and the step down: overshoot, settling time (the speed stays
within +-BAND Hz of the request from then on), the integral of the
absolute speed error (IAE) and the peak q current.
Usage: tools/speed_report.py uart.log [--band HZ] [--csv FILE]
"""
import argparse
import sys

F_SCALE = 400.0     # Hz electrical = Q15 1.0 (foc.h)
I_SCALE = 8.25      # A


def last_block(path):
    lines = open(path, errors="replace").read().splitlines()
    head = w = iq = None
    for ln in lines:
        if ln.startswith("SPD ") and not ln.startswith("SPD END"):
            head, w, iq = [int(x) for x in ln.split()[1:]], None, None
        elif ln.startswith("SPDW") and head:
            w = [int(x) * F_SCALE / 32768 for x in ln.split()[1:]]
        elif ln.startswith("SPDIQ") and head:
            iq = [int(x) * I_SCALE / 32768 for x in ln.split()[1:]]
    if not (head and w and iq):
        sys.exit("no complete SPD block in " + path)
    return head, w, iq


def metrics(w, iq, start, end, s_from, s_to, band):
    seg = w[start:end]
    step = s_to - s_from
    sign = 1 if step > 0 else -1
    over = max(0.0, max(sign * (x - s_to) for x in seg)) / abs(step) * 100
    settle = None
    for k in range(len(seg)):
        if all(abs(x - s_to) <= band for x in seg[k:]):
            settle = k
            break
    iae = sum(abs(s_to - x) for x in seg) * 0.001
    ipk = max(iq[start:end], key=abs)
    return over, settle, iae, ipk


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--band", type=float, default=1.0)
    ap.add_argument("--csv")
    a = ap.parse_args()
    (s0, s1, pre, hold, n), w, iq = last_block(a.log)
    if a.csv:
        with open(a.csv, "w") as f:
            f.write("ms,speed_hz,iq_ref_a\n")
            for k in range(n):
                f.write(f"{k},{w[k]:.3f},{iq[k]:.4f}\n")
    noise = max(w[:pre]) - min(w[:pre])
    print(f"steps {s0} -> {s1} -> {s0} Hz el; speed ripple at {s0} Hz before the step: {noise:.2f} Hz p-p")
    for name, a0, a1, f, t in (("up", pre, pre + hold, s0, s1), ("down", pre + hold, n, s1, s0)):
        over, settle, iae, ipk = metrics(w, iq, a0, a1, f, t, a.band)
        st = f"{settle} ms" if settle is not None else "not settled"
        print(f"{name:5s} overshoot {over:5.1f} %   settling (+-{a.band:g} Hz) {st:>11s}   "
              f"IAE {iae:6.3f} Hz s   peak iq {ipk:+.2f} A")


if __name__ == "__main__":
    main()
