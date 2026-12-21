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
| `i` | identify Rs and Ld at standstill (stops the motor first): rotor aligned on the d axis, Rs from two d currents (0.5 and 1.0 A), Ld from a voltage step; about 1.2 s. Values within half to twice the defaults are used (Lq scaled by the default Lq/Ld) until the next reset |
| `p` | motor data and gains; while running sensorless above 40 Hz, also Ke from the observer's back-EMF |
| `w` | speed step test (running sensorless at a steady 40-80 Hz): +40 Hz and back without the reference ramp, logged at 1 kHz, with an inertia estimate from the steps; `tools/speed_report.py uart.log` gives overshoot, settling time and IAE |
| `a` | live inertia adaptation of the speed loop on (default) / off |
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

Motor data (Rs 0.55 ohm, Ld 0.403 mH, Lq 0.512 mH, Ke 0.0154 V s/rad, 2 pole
pairs from the datasheet) and the controller tuning (bandwidths, start-up
currents, speed-loop gains) are structs in `src/motor_params.c`; the
fixed-point gains are computed from them at start-up and after an
identification run (`foc_gains_compute`, software float, outside the fast
loop). `make test-host` checks that the defaults give the gains the old
compile-time constants gave. The power stage's scales (+-8.25 A and 60.8 V
over the ADC range) are in `src/foc.h`.

**Identification** (`src/ident.c`, command `i`; design in
`docs/motor-params-design.md`). With the rotor held on the d axis: Rs =
(ud2 - ud1) / (id2 - id1) at 0.5 and 1.0 A, which cancels most of the
inverter's dead-time voltage; then the d PI's output is held and stepped by
ud2 - ud1, and tau = L / R comes from the 20 % and 80 % points of the
current rise ((t80 - t20) / ln 4, independent of the PWM delay); Ld = Rs
tau. The fast loop does integer work only; the result is computed in the
main loop. Measured on this setup (motor, cable, power stage):

| | datasheet | identified |
|---|---|---|
| Rs | 0.55 ohm | 1.06 ohm (step response: 1.16) |
| Ld | 0.403 mH | 0.63 mH (tau 0.60 ms) |
| Ke (observer, 40-120 Hz el) | 15.4 mV s/rad | 14.4-15.1 mV s/rad |
| current loop crossover / phase margin | 201 Hz / 81 deg | 289 Hz / 72 deg (design: 288 Hz) |
| -3 dB bandwidth, 0.5 A step rise | 238 Hz, 1.5 ms | 423 Hz, 0.8 ms (0.2 % overshoot) |

With the identified values the current loop lands on its design crossover;
the demo profile runs on them without faults. Rs may still read high: at
0.5-1 A the current ripple can cross zero within a PWM period, where the
dead-time voltage still depends on the current.

**Live inertia estimate** (`src/inertia.c`). While the motor runs on the
observer, the fast loop queues the speed estimate and the q current
reference once per millisecond; the main loop, in the spare CPU time, fits
iq = a df/dt + c sgn(f) + b f by recursive least squares (a = 2 pi J /
(pp Kt), plus Coulomb and viscous friction). All signals go through the
same second-order low-pass (2 x 9 ms) and df/dt is taken from the filter:
the speed estimate carries ripple at 3 and 6 times the electrical
frequency (about 2.8 Hz p-p at 60 Hz el), which a first-order derivative
let through and which biased J low by half. The covariance is forgotten
(0.5 s) only while the acceleration is above 50 Hz/s, so it doesn't grow at
constant speed. Every 200 ms the speed PI is set from a for a 10 Hz
bandwidth at zeta = 1 (kp = 2 ws a, ki = ws^2 a; Ke isn't needed). The
speed PI also stopped integrating into its limits (conditional
integration; the braking limit is only 0.3 A).

| Speed step 60 -> 100 -> 60 Hz el, settling to +-2 Hz | default gains | live inertia |
|---|---|---|
| J | - | 2.3-2.9 x 10^-6 kg m^2 from the demo alone; 2.93 after a step test (step method: 2.92-2.96) |
| speed PI kp / ki (firmware units) | 39 / 508 | 78-99 / 629-800 |
| step up: overshoot, settling, IAE | 40 %, 123 ms, 1.58 Hz s | 27 %, 74 ms, 1.07 Hz s |
| step down: overshoot, settling, IAE | 44 %, 139 ms, 1.73 Hz s | 9 %, 41 ms, 1.11 Hz s |
| peak iq on the step up | 0.59 A | 1.07 A |
| iq noise at a steady 60 Hz el (rms) | 8 mA | 20 mA |

The default gains work out to zeta of about 0.5 for this rotor. The live
estimate drifts 3-22 % low between demo cycles (the demo's speed ramps are
gentle, 80 Hz/s, so the acceleration current is small against the
noise); the gains follow it within that range.

## Measured (Linix 45ZWN24-40, no load, 24.6 V)

| | |
|---|---|
| Speed range in sensorless FOC | 40-120 Hz el (1200-3600 rpm), both directions; steps followed within 1 Hz |
| Phase current at constant speed | 0.2 A (40 Hz el) to 0.4 A (120 Hz el) peak |
| Back-EMF seen by the observer | 4.7 V at 50 Hz el, 7.5 V at 80 Hz el |
| Fast loop | 3070-3260 of the 10 000 cycles per PWM period (31-33 % CPU at 100 MHz) |
| Code size | about 23.1 K words, 9.3 K of them run from program RAM |

## Current-loop benchmark (the metrics of TI's SPRACL1B)

Command `b`, d-axis current at a fixed angle (0.6 A bias, 0.3 A sweep, 0.5 A
step), 10 kHz PWM and sampling, through `tools/bench_report.py`:

| | this demo (MC56F83789, 100 MHz, C) | TI F28379D (200 MHz, CPU + CLA + TMU, SPRACL1B) |
|---|---|---|
| latency, sampling to PWM update | 8.6-8.7 us | 0.96 us |
| current-loop bandwidth (90 degree phase lag) | 490 Hz | 5 kHz |
| phase margin | 81 degrees | 65 degrees |
| 0.5 A step | 1.5 ms rise, no overshoot | |

TI's F280049C (100 MHz): 1.8 us latency. On the way from 20.3 us: the
current path runs first in the fast loop, the ADC scan has two conversions
per converter (the ISR starts 1.2 us after the trigger), and the fast loop
(main.c's ISR, foc.c) and the toolchain's `libs/core` kernels run from
program RAM (`dsc-as --ram`): the flash runs at 25 MHz and code that runs
once per ISR misses its cache. The current controllers are tuned to 288 Hz
for a supply without current limit.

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
