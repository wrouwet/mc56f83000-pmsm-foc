# mc56f83000-pmsm-foc

Sensorless field-oriented control (FOC) of a 3-phase PMSM on the NXP
**MC56F83000-EVK** (56800EX DSC, MC56F83789) with the **FRDM-MC-LVPMSM**
power stage, written from scratch in C and built with the open
[dsp56800ex-open-toolchain](https://github.com/wrouwet/dsp56800ex-open-toolchain)
(LLVM/clang backend, assembler and probe tools, all native Linux).

It does what NXP's motor-control example for this board (user guide
UG10256) demonstrates, in its own code: scalar (V/f) control, current FOC,
and sensorless speed FOC with a back-EMF observer. At power-up it starts a
**demo** that runs the motor through a speed profile forever, in both
directions, and restarts by itself after a fault.

It is tuned for the **Linix 45ZWN24-40** motor (24 V, 2 pole pairs) that
comes with the FRDM-MC-LVPMSM kits.

## Hardware

- MC56F83000-EVK, jumpers set for motor control as in UG10256, Table 5.
- FRDM-MC-LVPMSM plugged onto the EVK; motor phases on its J7 terminals.
- 24 V DC supply for the FRDM-MC-LVPMSM (a current-limited lab supply is
  the safer choice while experimenting).

**Program the board before connecting the 24 V supply**, or, with the supply
connected, only through `make safe-flash` (below). An EVK running some other
program can leave the gate-driver inputs in any state.

## Build and run

    git clone https://github.com/wrouwet/dsp56800ex-open-toolchain
    (build it: see its README; the demo also uses its libs/core)
    git clone https://github.com/wrouwet/mc56f83000-pmsm-foc
    cd mc56f83000-pmsm-foc
    make                   # TOOLCHAIN=... if it isn't next to this directory
    make flash
    make uart              # serial console, 115200 8N1

Then connect the 24 V supply. After about two seconds the demo starts.

**Reflashing with the 24 V connected:** `make safe-flash` (with
`tools/uart-bridge.sh` running; `UART_DIR` points at its uart.in / uart.log).
It stops the motor over the UART, checks that the firmware reports STOP,
flashes an image whose outputs stay off at boot, and starts the demo again.
Never halt or reset the core while the motor runs: PWM freezes on one
voltage vector. With the outputs off, the floating PWM pins during the flash
are harmless on the FRDM-MC-LVPMSM: 4.7 k pull-downs on the low-side inputs,
the FAN7888's own input pull-downs and its shoot-through prevention.

## Using it

The console prints a status line five times a second while the motor runs:

    RUN sensorless speed FOC | Udc 24.55 V | req 60 Hz el | est 60 Hz el | Ipk 0.25 A | ia ... ib ... iq 0.16 | observer 60 Hz, BEMF 5.58 V | isr 4296 cyc | faults 0

| Key | Action |
|---|---|
| `d` | demo on/off (on at power-up) |
| `r` / `s` | run / stop (any manual key turns the demo off) |
| `+` / `-` | speed request +-5 Hz electrical (60 Hz el = 1800 rpm) |
| `m` | control mode while stopped: scalar V/f, current FOC with an open-loop angle, sensorless speed FOC |
| `c` | clear faults |
| `?` | status |
| `t` | inverter leg test (stopped) |
| `b` | current-loop benchmark (stopped): rotor aligned, d-axis current frequency sweep and step, about 4 s; `tools/bench_report.py uart.log` turns the output into the metrics below |

SW2 on the EVK starts and stops the motor.

Demo profile (electrical Hz): 60, 100, 120, 40, 80, stop, -60, -100, -40,
stop, and again. Faults (bit mask): 1 hardware over-current (comparator),
2 phase current above 4 A, 4 DC bus below 18 V for 5 samples in a row
(shorter dips are counted: "uv dips" and the lowest Udc in the status line),
8 above 30 V, 16 stall. In demo mode the application restarts 3 s after a
fault.

`tools/uart-bridge.sh` shares the serial port between programs: it
appends the board's output to `uart.log` and sends whatever is written to
the FIFO `uart.in`; `tools/uart-mirror.sh` shows the log and sends your keys.

## How it works

**Timing.** eFlexPWM A submodules 0-2 drive phases A-C: center-aligned,
complementary, 10 kHz, 1 us dead time. Submodule 0 triggers the ADC through
the crossbar 0.2 us after the start of each PWM period, when the low-side
switches conduct. Both ADC converters then sample the phase currents
(low-side shunts) and the DC-bus voltage in parallel, and the end-of-scan
interrupt runs the fast loop (`src/main.c`, `__vec_30`).

**Protection.** Comparator C watches the DC-bus current against its DAC; its
output reaches PWM fault input 0 through the crossbar and switches all six
outputs off in hardware, until software clears the flag. The fast loop also
trips on phase current, DC-bus voltage and stall. The outputs are off at
start-up and in every non-running state.

**Control** (`src/foc.c`, Q15 fixed point; the DSC has no FPU):
- Clarke and Park transforms with a quarter-wave sine table.
- d and q current PI controllers (288 Hz bandwidth, zeta = 1, gains from Rs,
  Ld, Lq), output limited to a circle of 0.9 Udc/sqrt(3).
- Space-vector modulation (min-max injection) with DC-bus compensation.
- Back-EMF observer in the estimated d-q frame: a current model of the
  motor and PI estimators for the back-EMF (300 Hz). The angle error is
  -e_gamma/e_delta; a tracking observer (PI, 70 Hz) turns it into speed and
  angle.
- Start-up: current offsets measured with the outputs off; rotor aligned
  with 1 A on the d axis (0.3 s); open-loop current-controlled ramp (1.2 A)
  to 45 Hz electrical with the tracking observer's speed preloaded; once the
  observer's angle error stays below 0.25 rad, control blends to the
  observer's angle over 0.2 s and the speed PI loop (1 kHz) takes over.
- Scalar mode: V/f with boost.

Motor parameters (Rs 0.55 ohm, Ld 0.403 mH, Lq 0.512 mH, Ke 0.0154 V s/rad,
2 pole pairs) and the power stage's scales (+-8.25 A and 60.8 V over the
ADC range) are constants at the top of `src/foc.c` and `src/main.c`.

## Measured (Linix 45ZWN24-40, no load, 24.6 V)

| | |
|---|---|
| Speed range in sensorless FOC | 40-120 Hz el (1200-3600 rpm), both directions; steps followed within 1 Hz |
| Phase current at constant speed | 0.2 A (40 Hz el) to 0.4 A (120 Hz el) peak |
| Back-EMF seen by the observer | 4.7 V at 50 Hz el, 7.5 V at 80 Hz el |
| Fast loop | 3070-3260 of the 10 000 cycles per PWM period (31-33 % CPU at 100 MHz) |
| Code size | about 7.6 K words |

## Current-loop benchmark (the metrics of TI's SPRACL1B)

Command `b`, d-axis current at a fixed angle (0.6 A bias, 0.3 A sweep, 0.5 A
step), 10 kHz PWM and sampling, through `tools/bench_report.py`:

| | this demo (MC56F83789, 100 MHz, C) | TI F28379D (200 MHz, CPU + CLA + TMU, SPRACL1B) |
|---|---|---|
| latency, sampling to PWM update | 14.6-17.7 us | 0.96 us |
| current-loop bandwidth (90 degree phase lag) | 490 Hz | 5 kHz |
| phase margin | 81 degrees | 65 degrees |
| 0.5 A step | 1.5 ms rise, no overshoot | |

TI's F280049C (100 MHz): 1.8 us latency. The current path runs first in
the fast loop with the assembly kernels of the toolchain's `libs/core`
(Clarke, Park, PI, inverse Park, SVM), but the benchmark's PWM counter
stamps show where the time still goes: the ISR starts 1.7-1.9 us after the
trigger (the ADC scan), the register save, the benchmark's own reference
generation and the C glue around the kernels take most of the rest. The
current controllers are tuned to 288 Hz for a supply without current limit.

Not done (compared with NXP's example): FreeMASTER, the encoder/position
loop, motor parameter identification, field weakening, and speed-dependent
tuning. The fast loop is plain C; slowly changing quantities (1/Udc by a
Newton-Raphson step, the q-axis voltage limit, 1/back-EMF) are updated at
1 kHz on separate ticks, so no tick carries more than one division.

## References

- NXP UG10256, *MCUXpresso SDK Field-Oriented Control of 3-Phase PMSM and
  BLDC Motors (MC56F83000-EVK)*: hardware setup, jumpers, motor data.
- NXP DRM148, *Sensorless PMSM Field-Oriented Control*: the control theory.
- NXP AN4680, *PMSM Electrical Parameters Measurement*.

No NXP source code is used. The board's wiring (pins, ADC channels,
comparator and crossbar routing) and the power stage's scales were taken
from NXP's documentation and SDK configuration for this board.

## License

MIT, see [LICENSE](LICENSE).
