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
directions (from 10 Hz el, on high-frequency injection, up to 120 Hz), plays a tune on it (Ode to Joy, every note a speed), and
restarts by itself after a fault.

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
| `i` | identify Rs and Ld again at standstill (stops the motor first; the first start after reset does this by itself): rotor aligned on the d axis, Rs from two d currents (0.5 and 1.0 A), Ld from a voltage step; about 1.2 s. Values within a quarter to four times the defaults are used (Lq scaled by the default Lq/Ld) until the next reset |
| `p` | motor data and gains; while running sensorless above 40 Hz, also Ke from the observer's back-EMF |
| `w` | speed step test (running sensorless at a steady 40-80 Hz): +40 Hz and back without the reference ramp, logged at 1 kHz, with an inertia estimate from the steps; `tools/speed_report.py uart.log` gives overshoot, settling time and IAE |
| `a` | live inertia adaptation and autotuning of the speed loop on (default) / off |
| `u` | autotune the speed loop again, from the values in use |
| `h` | saliency test (stops the motor first): rotor aligned (90 degrees further each run), then +-2 V at 5 kHz along 36 angles; L(theta), Ld, Lq and the rotor's d axis; about 1 s |
| `g` | cogging feedforward off / on (kept while off) |
| `<` / `>` | speed request by 1 Hz, by 0.1 Hz below 2 Hz (also `,` / `.`; `=` / `_` work as `+` / `-`: no shift key) |
| `j` | HFI test (stopped): rotor aligned at 90 degrees, the HFI estimate started 60/-60/30/-30/85 degrees off (0.3 s each), then the polarity test from 0 and from 180 degrees |
| `l` | log 1.5 s while running, or the next start (stopped; then `r`): speed estimate and iq reference at 1 kHz for 1.5 s from the end of the alignment |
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
  on the d axis (0.3 s); open-loop current-controlled ramp (1.2 A until
  the load is known, see below) to 45 Hz electrical with the tracking
  observer's speed preloaded (the switch-over speed: 2.5 V of back-EMF at
  the measured Ke, `e_merge`, about 27 Hz here); once the back-EMF is on the observer's delta
  axis and its angle error stays below 0.25 rad, control blends to the
  observer's angle over 0.2 s and the speed PI loop (1 kHz) takes over,
  its integral starting from the start current's part on the observer's q
  axis (the torque current). No lock within 1 s at the switch-over speed
  is a stall.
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

**Self-commissioning.** The controller works from three structs: the motor
data (`motor_t`), the design choices (`tuning_t`) and the fixed-point gains
computed from them (`foc_gains_t`). The defaults only need to be close
enough to start; the main loop measures and updates the rest in the CPU
time the fast loop leaves over:

1. On the first start after reset: Rs and Ld (identification above), then
   the current-loop and observer gains from them, then the start.
2. While running on the observer: Ke from the back-EMF estimate (a 10 s
   average at a steady speed above the switch-over).
3. The inertia, live, and the speed PI from it (below).
4. The speed PI's shape, by the autotuner (below), over the whole speed
   range the observer covers.
5. The saliency (command `h`, below), right after Rs and Ld: Lq from the
   measured Lq / Ld, and the start: high-frequency injection (HFI) above
   1.1, the open-loop ramp below.
6. The start current for the open-loop ramp (`src/startup.c`): 3 times the load current the live
   model expects at the switch-over speed (friction and the ramp's
   acceleration), at least 15 % of iq_max; a failed start raises a floor
   under it by 1.5 times. Here 0.38 A instead of the default 1.2 A.

**Start-up, measured** (command `l`). With 1.2 A the rotor sits up to 90
degrees from the ramp's angle, and the observer, starting from that angle,
could stay 90 degrees or more off: its angle error was taken as 0 when the
back-EMF wasn't on the delta axis, so it never converged and the lock test
passed anyway. At the switch the whole 1.2 A became torque: 45 -> 139 Hz.
Now the error saturates towards the rotor there, the lock needs the
back-EMF on the delta axis, and the speed loop starts from the torque
current (0.08 A of the 1.2 A); the start to 65 Hz peaks at 69.6 Hz. With
the learned 0.38 A the speed loop starts at 0.11 A against a load of
0.125 A and follows the ramp without a dip or bump.

**Live inertia estimate** (`src/inertia.c`). While the motor runs on the
observer, the fast loop queues the speed estimate and the q current
reference once per millisecond; the main loop fits iq = a df/dt +
c sgn(f) + b f by recursive least squares (a = 2 pi J / (pp Kt), plus
Coulomb and viscous friction). All signals go through the same
second-order low-pass (2 x 9 ms) and df/dt is taken from the filter: the
speed estimate carries ripple at 3 and 6 times the electrical frequency
(about 2.8 Hz p-p at 60 Hz el), which a first-order derivative let through.
Only strong accelerations (above 250 Hz/s, the autotuner's probe steps)
are fitted: on the 80 Hz/s ramps the acceleration current is the size of
the friction model's error, and at steady speed the speed loop's answer to
the ripple correlates iq with the noisy df; both pulled J 10-20 % low over
minutes. In between, the estimate holds. Only on the back-EMF above 25 Hz:
at low speed HFI's speed ripple and the cogging's real one, neither in iq,
passed as strong accelerations and pulled J to a third in 30 min of the
demo's 2-20 Hz segments (and the speed gains with it). Every 200 ms the speed PI is set
from a: kp = 2 ws a (10 Hz), ki = ki_ratio ws^2 a, Ke not needed. The
speed PI doesn't integrate into its limits (conditional integration; the
braking limit is only 0.3 A), works on a 1/16 Hz speed error (whole Hz
made the speed sit 0.5 Hz high and iq step by kp per Hz), and has
set-point weighting b (2-DOF: the proportional path sees a reference
low-passed at the PI zero, weighted by b).

**Speed loop autotuner** (`src/autotune.c`). At a steady speed request
from 30 Hz el (below, the observer has too little back-EMF; the speed loop
isn't closed there) up to the 120 Hz limit, the main loop now and then runs
a 1.5 s probe: a 20 Hz step and back (stepping down near the top speed) and
a 0.15 A load step, which the speed loop doesn't see, at the end. In the
demo it waits for a segment with 2 s left. The score is the time-weighted
absolute speed error (ITAE) of the three responses on the speed averaged
over one electrical period (which cancels the ripple), times a penalty for
overshoot above `os_max` (10 %); two probes per candidate. A compass search
over ki_ratio and b halves its steps until they are small, then stops
probing. The steps alone drove ki to its minimum (the integral only adds
overshoot there); the load step makes it pay for slow disturbance
rejection. kp stays at 2 ws a, so the iq noise doesn't change.

From the start values (ki_ratio 1, b 1) it converges in about 6 minutes of
the demo (44 probes spread over 30-60, 60-90 and 90-120 Hz) to ki_ratio
0.85, b 0.85, the same on three runs.

| Speed step 60 -> 100 -> 60 Hz el, settling to +-2 Hz | default gains | live inertia, plain PI | self-commissioned + autotuned |
|---|---|---|---|
| step up: overshoot, settling, IAE | 40 %, 123 ms, 1.58 Hz s | 27 %, 74 ms, 1.07 Hz s | 16 %, 90 ms, 0.86-0.92 Hz s |
| step down: overshoot, settling, IAE | 44 %, 139 ms, 1.73 Hz s | 9 %, 41 ms, 1.11 Hz s | 7-8 %, 120-130 ms*, 1.05-1.19 Hz s |
| peak iq on the step up | 0.59 A | 1.07 A | 0.94-1.04 A |
| steady speed error | 0.5 Hz | 0.5 Hz | 0.02 Hz |

\* settling against the raw estimate's ripple (2.7 Hz p-p) in a +-2 Hz band:
a single late ripple peak can stretch it (690 ms in one run whose period
average settled in 200 ms).

The inertia from the step test's integral method and from the live
estimate agree (2.48 and 2.49 x 10^-6 kg m^2 with the measured Ke of
14.4 mV s/rad).

**Low speed.** On the observer's speed loop the motor runs down to 20 Hz
el (600 rpm) for minutes (a 4.7 min soak without a fault); at 15 Hz the
estimate lost the angle after 136 s. The back-EMF (14.4 mV s/rad) falls
with speed while the inverter's dead-time voltage (0.13 V, from the Rs
test), the Rs error and the current-sensing noise don't.

**Saliency** (command `h`, `src/saliency.c`). With the rotor held, a +-2 V
square wave at half the PWM rate along 36 angles gives L(theta) from the
current's change per period, U Ts / delta i; a fit of L0 + A cos(2 theta -
phi) gives Ld, Lq and the rotor's d axis (modulo 180 degrees):

| rotor d axis | Ld | Lq | Lq/Ld |
|---|---|---|---|
| -34 deg (aligned at 0, three runs) | 0.764 mH | 0.972-0.974 mH | 1.272-1.275 |
| 90.6 / 271.1 deg (aligned at 90 / 270) | 0.759 / 0.743 mH | 0.958 / 0.955 mH | 1.263 / 1.285 |
| 28 / 29 deg (aligned at 180 / 0) | 0.788 / 0.772 mH | 0.940 / 0.939 mH | 1.194 / 1.217 |

Aligned at 90 and 270 degrees the rotor stays and the test finds it within
1 degree; aligned at 0 or 180 it settles about 30 degrees away (cogging)
once the current is off, and the test sees that. The saliency, 1.19-1.29
depending on the position (the datasheet's 1.27), is enough for
high-frequency injection at standstill.

**High-frequency injection** (`src/foc.c`, tuning `u_hfi`, `hfi_hz`).
Below 15 Hz el (by the ramped speed reference) a +-2 V square wave at
half the PWM rate (5 kHz) goes on the estimated d axis. The current loops
see the mean of two samples (the injection's ripple cancels); the change
between them is the response: across the estimate, signed by the change
along it and over its size, it is (Lq - Ld) / (Lq + Ld) sin 2 dtheta,
the angle error, which drives the same tracking observer as the back-EMF
(so the handovers at 15 and 25 Hz carry the angle and speed over). The
rotor's d and -d axes both attract it: at the start, after 0.2 s of
tracking, 8 alternating d current pulses of 1 A, 5 ms each, tell them
apart (the current that adds to the magnet's flux saturates the iron, the
ripple grows by 19 %; longer pulses turned the rotor over, -d being an
unstable position), and the estimate is turned by 180 degrees if needed.
Then the speed loop runs from standstill; no open-loop ramp.

Measured: from start errors of 30 to 85 degrees the estimate settles on the
rotor within 5-15 ms and 1-2 degrees; polarity right in every run. The
motor holds 0 Hz, runs 10-40 Hz both ways and reverses through zero; a
4 min demo soak with HFI starts: 9 starts, 0 failed, 0 faults. At 20 Hz
el the speed estimate shows the cogging (6 times the electrical
frequency, 3.4-3.7 Hz on both the back-EMF observer and HFI: real) and,
on HFI only, parts at 2 and 4 times (2.5 and 1.3 Hz: the saliency changes
with the rotor's position, about +-3.6 degrees of angle error). A 3.5 V
injection didn't change them (not the inverter's dead time).

Three refinements, all running in the background:
- **HFI's error map, learned.** While HFI runs and the back-EMF also sees
  the rotor (12-30 Hz: the demo's 10 and 20 Hz segments and every start),
  the fast loop sums the difference of the two angle errors times cos and
  sin of 2 and 4 theta; every 0.4 s the main loop integrates it into a
  correction that HFI subtracts from its error. Not 6 theta: the cogging's
  real motion at 6 f reaches the two estimators differently, and learning
  it wandered. It settles in a few minutes of the demo at about 3-5
  degrees (cos/sin 2 theta) and under 2 degrees (4 theta). `a` (adaptation
  off) clears it.
- **The handover from HFI to the back-EMF** blends the two errors over
  25 ms with the injection still on: switching in one tick lost the angle
  twice in a 4 min soak (stall faults); blended, 0 in 10 min.
- **The speed loop below 30 Hz** sees the speed averaged over one cogging
  period, at most 8 ms (17 ms at 10 Hz cost the loop its margin: it rang
  at 15 Hz).
- **Full current both ways below 20 Hz.** The braking limit (0.3 A, the
  adapter can't take energy back) follows the speed estimate's sign; at a
  crawl HFI's +-5 Hz flipped it, and holding against a hand that pushes the
  rotor back is braking: the motor had little torque at low speed. Below
  20 Hz the braking power (torque times speed) stays under the copper loss
  (5.4 W against 6.2 W at 2 A and 20 Hz), so iq_max applies both ways.

| HFI, speed estimate | before | map + averaging |
|---|---|---|
| 20 Hz: 2 f / 4 f ripple | 2.5-3.6 / 1.1-1.3 Hz | 0.49 / 0.47 Hz |
| 20 Hz: iq noise (sd) | 115-123 mA | 11 mA |
| 10 Hz: iq noise (sd) | 115-141 mA | 67 mA |
| 10 Hz: speed sd | 6.2-6.4 Hz | 6.0 Hz |

The 6 f part (4.6-4.9 Hz) is the cogging itself, now left to the rotor
instead of fought with current.

**Cogging feedforward, learned** (`g` switches it off and on). At a crawl
(0.5-2.5 Hz el: the demo's 2 Hz segments) the 10 Hz speed loop is fast
compared with the cogging (6 periods per electrical turn, 12 Hz), so its
output carries the cogging torque, inverted. The fast loop sums that
output times cos and sin of 6 and 12 theta; every 0.4 s the main loop
integrates it into a q current feedforward by angle, until the speed
loop's own output has no cogging left. It settles at about 210 mA at
6 theta and 70 mA at 12 theta (the friction current is 0.1 A) in a few
demo cycles, the same in both directions. It fades out by 10 Hz.

| speed estimate sd (one run each) | feedforward off | on |
|---|---|---|
| +2 Hz | 7.4 Hz (6 f: 1.6 Hz) | 4.6 Hz (6 f: 0.6 Hz) |
| -2 Hz | 6.2 Hz | 3.5 Hz |
| +5 Hz | 8.5 Hz | 5.4 Hz |
| +10 Hz | 6.1 Hz | 5.9 Hz (no better; other ripple grew) |

The iq noise grows (98 -> 131 mA at 2 Hz): the feedforward is the
current that cancels the cogging.

**I/f at very low speed** (tuning `if_hz` 1 Hz, `i_if` 1 A). Up to 1 Hz
el (by the ramped reference; back to closed loop above 1.5 Hz) the motor
runs open loop: 1 A on the d axis of an angle that turns at the requested
speed, the rotor following it like a stepper (its lag grows with the
load; at 0 Hz it holds). HFI, injected on that axis, measures the lag
(+-15 degrees here: the cogging against 1 A), so the angle is known all
the time; the hand-over back to closed loop starts the speed loop from the
torque current (1 A times the sine of the lag) and ramps the d current out
over 50 ms. Polarity: 1 A on the rotor's d axis adds to the magnet's flux
and HFI's ripple grows (8-16 % here); on -d, an unstable position that
friction can hold and HFI can't tell from d, it would shrink, and the
angle is turned by 180 degrees (a start whose polarity was wrong ended
with the speed loop pushing backwards). The demo crawls at +-1 Hz on it.

**Learned parameters in flash** (`src/store.c`, `src/pmem.asm`). The
motor data, Rs at commissioning, the inertia model, the autotuner's
result and the cogging and HFI maps go into the last P flash sector (with
a check sum), while stopped, when something new has been learned and at
most every 30 min after that (flash wear); the erase and program run from
program RAM with the interrupts off (about 20 ms). The sector survives
reflashing (dsc-probe erases only what an image covers). After a reset the
first identification decides: Rs and Ld within 25 % of the stored ones is
the same motor, and the rest is restored (the speed gains right from the
first start); else it learns from scratch.

**Rs while running** (`src/ident.c` rsp_*). Every 60 s at a steady 40-100 Hz
on the back-EMF, the d current goes to 0.5 A, then 1.0 A, 150 ms each (the
same sign: the inverter's dead-time voltage cancels, as at standstill; a d
current makes no torque, the speed doesn't notice); Rs = delta ud /
delta id, smoothed into the motor data and the observer's and the current
loops' gains while running. `p` shows the change since commissioning as a
temperature rise (copper, 0.393 %/K).

**Torque ripple under load at 2-15 Hz.** On HFI the speed estimate
spreads about +-5.5 Hz (sd) at 5 Hz el, and the speed loop turned it
into q current noise a hand holding the shaft felt as jitter. On HFI the
tracking observer and the speed loop now run at half their bandwidth
(kp / 2, ki / 4 each). The current noise at 15-100 Hz (without the
cogging feedforward's 6 f and 12 f): unloaded 82 -> 44 mA rms at 5 Hz,
69 -> 34 at 10 Hz, 75 -> 61 at 2 Hz; held by hand (0.4-0.5 A of load)
81-103 -> 78-80 mA rms, and it feels smooth.

**The song.** After the 80 Hz segment the demo plays Ode to Joy: every note
is a step of the speed reference (no ramp, with fractional Hz so the notes
are in tune), and the motor's tone follows its speed. C is 60 Hz el; the
tune spans G 45 to G 90 Hz. A repeated note is struck again by a 50 ms dip
a whole tone down. Measured: the held notes within 0.4 cents, each step
within 1 Hz in about 15 ms.

## Measured (Linix 45ZWN24-40, no load, 24.6 V)

| | |
|---|---|
| Speed range in sensorless FOC | 40-120 Hz el (1200-3600 rpm), both directions; steps followed within 1 Hz |
| Phase current at constant speed | 0.2 A (40 Hz el) to 0.4 A (120 Hz el) peak |
| Back-EMF seen by the observer | 4.7 V at 50 Hz el, 7.5 V at 80 Hz el |
| Fast loop | 3070-3260 of the 10 000 cycles per PWM period (31-33 % CPU at 100 MHz) |
| Code size | about 26.9 K words; main.c, foc.c and the core kernels run from program RAM |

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
