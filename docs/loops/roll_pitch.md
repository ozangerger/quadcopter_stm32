# Roll and pitch attitude loop

Status: flown, predictor off (`PREDICTOR_ENABLE 0`). Source:
[`src/controller.c`](../../src/controller.c), function `controller_update`. The
tables marked generated are written by
[`scripts/loop_roll_pitch.py`](../../scripts/loop_roll_pitch.py); the check
`scripts/loop_roll_pitch.py --check` fails when they no longer match the source.

Roll and pitch are one loop: same structure, same gains, same plant model. The
sign conventions and the mixer are in [control.md](../control.md).

## 1. Purpose and scope

The loop holds the roll or pitch angle the sticks ask for (up to ±30°) by
changing the motor differential. It is two loops in a cascade: an angle loop
(P, with stick feedforward) around a rate loop (PID), both at 1 kHz.

Not in this loop: yaw (heading hold, [heading_hold.svg](../heading_hold.svg)),
the collective and its compensations, and the delay predictor (disabled, see
control.md). The mixer, its limits and the motors are treated as part of the
plant (§4) or as nonlinearities (§6).

## 2. Block diagram

![roll and pitch loop in Ogata form](roll_pitch_blocks.svg)

The angle error (R − H<sub>θ</sub>·Y) goes through the angle P. The stick feedforward,
0.45 times the filtered rate of change of the setpoint, joins it. The sum, less
the filtered gyro rate, is the rate error E(s). The PI acts on E(s); the D term
acts on the measured rate, not on the error, so a setpoint step gives no
derivative kick. The control signal U(s) is the motor differential. The
disturbance D(s) (centre of gravity offset, wind, the other axis) enters at the
plant input.
The values are in the parameter list under the diagram, each with its source
name; H<sub>ω</sub> and H<sub>θ</sub> share the gyro notch bank (§5).

The same loop as the firmware sees it, with every number from the source:
[attitude_loops.svg](../attitude_loops.svg).

## 3. Symbols

| Symbol | Source variable | Unit | Range / limit |
|---|---|---|---|
| R(s) | `out->angle_sp[i]` | rad | ±30° |
| E(s) | `err` (rate error, after the angle loop) | rad/s | rate setpoint ±150 °/s |
| U(s) | `out->torque[i]` | 1.0 = 1000 µs | mixer limits it (§6) |
| Y(s) | roll or pitch angle | rad | |
| ω(s) | `out->rate[i]` (filtered gyro) | rad/s | |
| D(s) | not measured | rad/s² at the plant input | not identified |
| N(s) | gyro noise, not measured | rad/s | not identified |

## 4. Plant G<sub>p</sub>(s)

    ω(s) / U(s) = G_p(s) = K e^(−s T_d) / s        Y(s) = ω(s) / s

The body rate is the integral of the motor differential, delayed. Motor lag and
dead time are lumped into one delay T<sub>d</sub>; the first-order lag is not separated
from the pure delay.

<!-- gen:model -->
| Parameter | Value | Unit | Source |
|---|---|---|---|
| K, gain from motor differential to body acceleration | 0.27 | rad/s² per µs (= 270 per unit of output) | `tune_attitude.K` |
| T<sub>d</sub>, motor lag and dead time together | 48 | ms | `tune_attitude.TD` |
<!-- /gen -->

How it was identified: fitted to flights 23, 24 and 30 (hover, roll and pitch),
using only the response to stick inputs, because the loop feeds gyro
disturbances back into the motors and biases a direct fit
([control.md, "Motor lag"](../control.md)). Roll: the model explains 98 % of
the stick-driven rate. Pitch: the sticks moved it too little for a good fit
(11 %, K 0.28, 36 ms), so the roll values are used for both axes. K is about
half the estimate from the weight and inertia table in control.md.

Check by replay, with this controller around the model
(`scripts/tune_attitude.py`, gains as flown in those logs): the rate from the
sticks alone is explained to 59–82 % on roll and 46–60 % on pitch, and the
motor command of the copy correlates 0.92–0.99 with the flown one.

Not identified, and what would identify it:

- The split of T<sub>d</sub> into lag and pure delay (the predictor assumes 30 ms of lag,
  `PRED_TAU`). A frequency sweep of the motors on the rig would separate them.
- K as a function of the operating point. Thrust grows about with command², so
  K changes with the collective and with battery voltage; the margins in §8
  cover ±30 %, which is an assumed range, not a measured one.
- Pitch dynamics on their own (the pitch fit is weak). A pitch stick sweep in
  flight would identify it.
- The disturbance and noise spectra (§10).

## 5. Controller G<sub>c</sub>(s)

Continuous form, per axis, with the angle loop folded in:

    ω_sp(s) = A_p · (R(s) − H_θ(s) Y(s)) + K_ff · s/(1 + s/ω_ff) · R(s)        clamped to ±MAX_RP_RATE
    E(s)    = ω_sp(s) − H_ω(s) ω(s)
    U(s)    = (K_p + K_i/s) E(s) − K_d · s/(1 + s/ω_d) · H_ω(s) ω(s)

H<sub>ω</sub> is the notch bank and the 2nd-order gyro low-pass; H<sub>θ</sub> is the notch bank
alone, because the attitude filter integrates the notched gyro. The notch bank
is shared: it feeds both the rate loop (through the low-pass, H<sub>ω</sub>) and
the attitude estimate (H<sub>θ</sub>). The estimate also has an accelerometer
correction (Mahony gain `ATT_KP` 1.0 on the ground, `ATT_KP_FLIGHT` 0.1 in
flight, `src/main.c`), which the model leaves out.

Implemented at 1 kHz (`dt` = 1 ms). The integrator is a forward-Euler sum, the low-passes are
a bilinear 2nd-order biquad (gyro) and first-order exponential filters (D and
feedforward). The loop model of §8 treats all of them as continuous time and
leaves out the half-sample delay; at the 1.75 Hz crossover it is 0.3° of
phase.

<!-- gen:gains -->
| Gain / filter | Source name | Value | Unit |
|---|---|---|---|
| Angle loop P | `angle_p` | 3 | rad/s per rad |
| Rate P | `kp` | 0.04 | output per rad/s |
| Rate I | `ki` | 0.04 | output per rad |
| Rate D (on the measured rate) | `kd` | 0.0005 | output per rad/s² |
| Feedforward gain | `FF_ANGLE_GAIN` | 0.45 | on d(angle setpoint)/dt |
| Feedforward low-pass | `FF_ANGLE_LPF_HZ` | 10 | Hz |
| Gyro low-pass, 2nd order | `GYRO_LPF_HZ` | 50 | Hz |
| D-term low-pass, 1st order | `DTERM_LPF_HZ` | 50 | Hz |
| Sample rate | | 1000 | Hz |
<!-- /gen -->

Why these values is in [control.md, "Limits and gains"](../control.md).

## 6. Nonlinearities

<!-- gen:limits -->
| Block | Limit | Value | Source |
|---|---|---|---|
| Stick dead band | ± | 8 µs around centre | `DEADBAND_US` |
| Angle setpoint | ± | 30 ° | `MAX_ANGLE` |
| Rate setpoint (clamp after the angle loop and feedforward) | ± | 150 °/s | `MAX_RP_RATE` |
| Integrator | ± | 0.05 (50 µs) | `I_LIMIT[0..1]` |
| Motor commands | idle, ceiling | 0.15, 0.70 | `CTRL_IDLE`, `CTRL_MOTOR_MAX` (mixer) |
<!-- /gen -->

Anti-windup is conditional integration: the integrator is held while a motor
that its output feeds is at the ceiling or idle and its next step would push
further in; it may still unwind. The integrator runs only while armed, with the
throttle at 1390 µs or more and roll and pitch within 20°; otherwise it is
reset ([control.md](../control.md), "Mixer").

The analysis in §8 and §9 is linear and holds while none of these is active. In
a hard manoeuvre the mixer ceiling is the one that matters: a motor at the
ceiling loses its share of the correction, and the loop gain drops (the loop
then has the downward gain margin of §8 to spare).

## 7. Specifications and result

No specification was written down for this loop before this page. The targets
below are Ogata's rules of thumb for a satisfactory loop (phase margin 30° to
60°, gain margin above 6 dB, Ms below about 2) and are **proposed**, not
agreed; the rows marked "none set" need a decision.

<!-- gen:spec -->
| Requirement | Target | Achieved (model) | Evidence |
|---|---|---|---|
| Phase margin | ≥ 30° (rule of thumb, proposed) | 43° nominal, 28° worst | §8, computed |
| Gain margin, upward | ≥ 6 dB (rule of thumb, proposed) | 9.1 dB nominal, 4.6 dB worst | §8, computed |
| Peak sensitivity Ms | ≤ 2 (rule of thumb, proposed) | 1.69 nominal, 2.89 worst | §8, computed |
| Rise time 10–90 % | none set | 0.22 s | §9, simulated |
| Overshoot | none set | none (peak 99.7 %) | §9, simulated; flight 42 went 1.1° past a 14.5° move at FF 0.6 |
| Settling time (2 %) | none set | 0.85 s | §9, simulated |
| Steady-state error to a step | 0 | 0.3 % of the step left after 3 s | §9, simulated (integrator) |
| Command noise above 20 Hz | none set | 4.7 µs rms (flight 43) | `docs/control.md`, measured |
<!-- /gen -->

## 8. Frequency domain

    L(s) = G_p(s) · [ (K_p + K_i/s)(A_p H_θ/s + H_ω) + K_d s/(1 + s/ω_d) H_ω ]

L is the loop broken at the plant input (Ogata's open-loop transfer function
G<sub>c</sub> G<sub>p</sub> H, with the angle loop folded in). It is conditionally stable: with the
integrator and the angle loop it falls off as 1/s³ at low frequency, so the
phase starts at −270°, and the gain can fall as well as rise before the loop
goes unstable. The margins therefore come in two directions.

![open loop Bode plot](roll_pitch_bode.svg)

Red arrows: the phase margin (PM) is the gap between the phase and −180° at the
gain crossover; each gain margin (GM) is the gap between the magnitude and 0 dB
at a −180° crossing, upward (the gain may rise by that much) or downward (it
may fall by that much). The dashed curves have gain and delay each off by 30 %.
The numbers on the plot and in the table below come from the same computation.

The inner rate loop on its own (the angle loop opened), for tuning the rate PID
first:

![inner rate loop Bode plot](roll_pitch_bode_rate.svg)

<!-- gen:margins -->
| Quantity | Nominal | Worst, gain and delay each ±30 % |
|---|---|---|
| Gain crossover of L, angle and rate loop together | 1.75 Hz | |
| Phase margin | 43° | 28° |
| Gain margin upward (gain may rise by) | 9.1 dB | 4.6 dB |
| Gain margin downward (gain may fall by) | 21.2 dB | 17.4 dB |
| Peak sensitivity Ms = max 1/\|1+L\| | 1.69 (4.6 dB) | 2.89 (9.2 dB) |
| Rate loop alone (inner), crossover | 1.73 Hz | |
| Rate loop alone, phase margin | 59° | |
| Rate loop alone, gain margin up / down | 9.3 dB / no limit | |
<!-- /gen -->

The nominal margins agree with `scripts/tune_attitude.py` (gain set B: phase
margin 43°, peak 1.7; off by 30 %: 28°, peak 2.9). The upward gain margin
under the ±30 % spread is below the proposed 6 dB, which is the one place the
loop is thin: a motor or battery that gives 30 % more gain with 30 % more
delay at the same time is the case that matters.

Model used: §4, with the notch bank of the hover (82, 164, 246 Hz and 62 Hz) as
fixed notches. The firmware moves the harmonic notches with the throttle
(`notch_f1_from_thr` in `src/main.c`); that is not modelled and not
parsed, so the notch phase near the crossover is assumed.

## 9. Time domain

![step response](roll_pitch_step.svg)

<!-- gen:step -->
| 10° setpoint step | Time to 90 % | Rise 10–90 % | Overshoot | Settling (2 %) |
|---|---|---|---|---|
| With feedforward (as flown, FF = 0.45) | 0.31 s | 0.22 s | none (peak 99.7 %) | 0.85 s |
| Feedback only (FF = 0) | 0.53 s | 0.41 s | none (peak 99.6 %) | 1.09 s |
<!-- /gen -->

Model and controller copy, linear, no mixer limits, a true step in the
setpoint (a pilot's stick moves more slowly, so the feedforward spike is
smaller in flight). The model has no overshoot at FF 0.45, as control.md says.
The time to 90 % does **not** agree with control.md, which quotes 0.40 s for FF
0.45 and 0.41 s for these gains; this step gives 0.31 s. The step used by
whoever wrote that figure is not recorded, so the difference is not explained
(see §12).

Not yet in a log: flight 43 had no quick pitch moves, so the predicted
absence of overshoot at FF 0.45 is still to be checked against a flight
(control.md, "Angle loop").

## 10. Disturbance and noise

| Input | Enters at | Effect on Y | Cost on U |
|---|---|---|---|
| D(s), centre of gravity offset | plant input | constant: the integrator takes it out (about 35 µs at hover for 1.5 cm); `I_LIMIT` must cover it | steady offset in U |
| D(s), wind and the other axis | plant input | not measured | not measured |
| N(s), gyro noise and vibration | rate feedback | passes through H<sub>ω</sub> and the D term | 4.7 µs rms above 20 Hz in flight 43 (3 to 4 µs before D was raised) |

The D gain is limited by this noise: 0.0005 put 9 to 13 µs rms above 20 Hz on
the motor commands before the notches (flight 33), 3 µs without D.

## 11. Evidence and reproduction

    python3 scripts/loop_roll_pitch.py          # rewrite the generated blocks, diagram and figures
    python3 scripts/loop_roll_pitch.py --check  # fail if the page no longer matches the source
    python3 scripts/tune_attitude.py            # replay check and the gain-set comparison (20 s)

## 12. Assumptions and open points

- **Assumed:** gain and delay each within ±30 % of the fit. Breaks when: the
  collective or the battery moves K by more than that; the upward gain margin
  is 4.6 dB in the worst corner. Check on the hardware: an oscillation test at
  low and high battery voltage.
- **Assumed:** the hover notch frequencies. Breaks when: the notches move with
  the throttle and their phase near the crossover differs.
- **Assumed:** the angle estimate is the integral of the notched gyro. Breaks
  when: the accelerometer correction matters, which it does on the ground and
  for slow drifts in flight (gain 0.1). It adds a slow loop below the crossover
  that is not in L(s).
- **Open:** pitch is identified from roll (§4).
- **Open:** no flight with quick pitch moves since FF 0.45 (§9).
- **Open:** the targets of §7 are proposals; overshoot, rise time and noise
  have none.
- **Open:** the 90 % time of §9 (0.31 s) against control.md (0.40 s): find out
  which setpoint move produced the control.md figure and rerun it here.
- **Open:** `docs/control.md` quotes 64–85 % (roll) and 50–62 % (pitch) for the
  replay of the stick-driven rate; `scripts/tune_attitude.py` now prints
  59–82 % and 46–60 %. One of the two is out of date.
