# Yaw loop (heading hold and yaw rate)

Status: flown, predictor off (`PREDICTOR_ENABLE 0`). Source:
[`src/controller.c`](../../src/controller.c), functions `heading_hold` and
`controller_update`. The tables marked generated are written by
[`scripts/loop_yaw.py`](../../scripts/loop_yaw.py); the check
`scripts/loop_yaw.py --check` fails when they no longer match the source or the
logs.

The structure is the roll and pitch loop of [roll_pitch.md](roll_pitch.md)
with three differences: the outer loop is a heading reference model instead of
a stick-to-angle map, there is no D term, and the plant has damping (no pure
integrator). The plant delay is **assumed**, not identified (§4).

## 1. Purpose and scope

The loop holds the heading the yaw stick asks for, or the heading at lift-off
when the stick is centred, by changing the torque difference between the two
clockwise and the two counter-clockwise motors. It is a cascade: a heading loop
(P, with a reference that moves at the stick rate) around a yaw rate loop (PI),
both at 1 kHz.

Not in this loop: roll and pitch ([roll_pitch.md](roll_pitch.md)), the
collective and its compensations, and the reference handling that has no
transfer function (§6). Below lift-off (collective under 1385 µs) the heading
loop is off and the stick sets the yaw rate directly; the rate loop alone then
applies (the inner Bode plot in §8). The mixer, the motors and the propellers
are part of the plant (§4) or nonlinearities (§6).

## 2. Block diagram

![yaw loop in Ogata form](yaw_blocks.svg)

The stick gives a yaw rate R(s). The acceleration limit turns it into the
reference rate ω<sub>ref</sub>, which is integrated to the reference heading.
The heading error goes through A<sub>p</sub>; the reference rate is added as a
feedforward, so while the stick is held the heading loop only has to correct
the lag. The sum, less the filtered gyro rate, is the rate error E(s). A PI acts
on E(s), with no D term. The output is limited (sat), the yaw bias, a function
of the collective T, is added, and the disturbance D(s) enters at the plant
input. U(s) is the torque difference, in the mixer's yaw column
(+, −, +, − for motors 1 to 4).

The heading Y(s) is the integral of the gyro rate. There is no magnetometer and
no accelerometer correction for yaw, so H<sub>ψ</sub> is the notch bank alone
and the heading drifts (§12). H<sub>ω</sub> and H<sub>ψ</sub> share the gyro
notch bank (the three throttle-tracked harmonics; the fixed 62 Hz resonance
notch acts on roll and pitch only, `src/main.c`).

This figure keeps to the linear loop. The shaping of the stick input and the
limits on the way to the motors are in two detail diagrams (§6): the
[reference and heading correction](yaw_reference.svg) and the
[rate PI to the motors](yaw_output.svg).

The same loop as the firmware sees it, with every number from the source:
[heading_hold.svg](../heading_hold.svg) and [system_loop.svg](../system_loop.svg).

## 3. Symbols

| Symbol | Source variable | Unit | Range / limit |
|---|---|---|---|
| R(s) | yaw stick, `rc_yaw` | rate, °/s | ±90 °/s (`MAX_YAW_RATE`) |
| ω<sub>ref</sub> | rate of the heading reference | rad/s | same, after the acceleration limit |
| E(s) | `err` (rate error, after the heading loop) | rad/s | correction ±45 °/s (§6) |
| U(s) | `out->torque[2]`, before the bias | 1.0 = 1000 µs | ±0.2 (§6) |
| T | collective, `thr_us` | 1.0 = 1000 µs | |
| Y(s) | heading, relative, from the gyro | rad | wraps at ±180° |
| ω(s) | filtered gyro rate z, `out->rate[2]` | rad/s | |
| D(s) | not measured | rad/s² at the plant input | not identified |
| N(s) | gyro noise, not measured | rad/s | not identified |

## 4. Plant G<sub>p</sub>(s)

    ω(s) / U(s) = G_p(s) = K e^(−s T_d) / (s + c)        Y(s) = ω(s) / s

The yaw rate follows the torque difference with a delay, and is damped by the
propeller drag; the roll and pitch model has no damping term. The yaw torque
comes only from the change of drag of the propellers, so K is much smaller than
for roll (control.md: about 3 against 55 rad/s² per 0.1 output).

<!-- gen:model -->
| Parameter | Value | Unit | Source |
|---|---|---|---|
| K, gain from yaw torque to yaw acceleration | 0.0417 | rad/s² per µs (= 41.7 per unit of output) | fitted, T<sub>d</sub> = 48 ms |
| c, damping | 2.33 | 1/s | fitted, T<sub>d</sub> = 48 ms |
| T<sub>d</sub>, lag and dead time together | 48 | ms | **assumed**: the roll value |
<!-- /gen -->

How it was identified. The loop feeds the gyro back into the motors, so a direct
least-squares fit of the rate on the motor command is biased. The fit uses
instrumental variables: the yaw stick (the logged setpoint, shifted by −0.2 to
+0.3 s) is the instrument, because it does not depend on the disturbances that
the loop feeds back. Data: eight flights with a lot of yaw stick (30, 32, 35,
36, 37, 41, 55, 57), airborne only, 250 Hz logs, band 0.3 to 5 Hz. The command
is the yaw differential of the four motors, (m1 − m2 + m3 − m4) / 4 in µs; the
acceleration is the derivative of the gyro rate. The model is
dω/dt = K u(t − T<sub>d</sub>) − c ω.

<!-- gen:fit -->
| T<sub>d</sub> assumed | K [rad/s² per µs] | c [1/s] | Moment residual |
|---|---|---|---|
| 0 ms | 0.0376 | 1.47 | 0.021 |
| 24 ms | 0.0395 | 1.89 | 0.038 |
| 48 ms (used) | 0.0417 | 2.33 | 0.069 |
| 96 ms | 0.0477 | 3.35 | 0.181 |
<!-- /gen -->

What the fit says and does not say:

- K is between 0.037 and 0.042 rad/s² per µs for any assumed delay up to 48
  ms. The estimate of [control.md](../control.md) (about 3 rad/s² per 0.1
  output, 0.030 per µs) is 20 to 30 % lower, the same order; the weight and
  inertia table behind it is itself approximate.
- The delay is **not identified**. The data prefer no delay at all (the
  residual falls towards 0 ms, and even to a slightly negative value, which is
  not physical and means that the 0.3 to 5 Hz band and the instrument cannot
  separate a delay of a few tens of ms from the damping). The roll and pitch
  value of 48 ms is used because the motors and ESCs are the same; it is a
  conservative choice (it takes margin away), not a measurement.
- c, the damping, moves with the assumed delay (1.5 per second at 0 ms, 2.3 at
  48 ms): a delay and a damping are partly interchangeable in this band.

<!-- gen:check -->
| Check | Result |
|---|---|
| Best moment residual over T<sub>d</sub> from −24 to 120 ms | 0.017 at -16 ms |
| 0.3–5 Hz yaw rate explained by the plant driven by the logged motors, T<sub>d</sub> = 48 ms | 38 % |
| Same, T<sub>d</sub> = 0 | 39 % |
| Logged yaw output less integrator vs. K<sub>p</sub> · (setpoint − rate), correlation per flight | 30: 0.98, 32: 0.95, 35: 0.96, 36: 0.96, 37: 0.99, 41: 0.95, 55: 0.95, 57: 0.97 |
<!-- /gen -->

The plant explains only a minority of the band-limited yaw rate (the second row
above): the yaw rate in these flights also moves with what the model leaves out
(yaw disturbance from the roll and pitch manoeuvres, the thrust loss
compensation, the bias). So K and c are estimates with a large uncertainty,
and the ±30 % spread of §8 is an assumed range, not a measured one. The last row
checks that the logged yaw output follows K<sub>p</sub> (setpoint − rate) in
every flight, which confirms the controller side of the model.

Not identified, and what would identify it:

- The delay, and its split into lag and dead time. A yaw rate step or a
  chirp on the rig, or a flight with a yaw chirp, with the injected signal
  logged; the 250 Hz SD log is enough up to about 25 Hz (see
  [the roll and pitch plan](../identification/roll_pitch_experiment_plan.md)).
- K as a function of collective and battery voltage (as for roll).
- The disturbance and noise spectra (§10).

## 5. Controller G<sub>c</sub>(s)

Continuous form:

    ω_ref(s) = (accel-limited) R(s)                        Y_ref(s) = ω_ref(s) / s
    ω_sp(s)  = ω_ref(s) + A_p · (Y_ref(s) − H_ψ(s) Y(s))       correction clamped to ±YAW_CORR_MAX
    E(s)     = ω_sp(s) − H_ω(s) ω(s)
    U(s)     = (K_p + K_i/s) E(s)                              clamped to ±YAW_LIMIT, then + K_b (T − T_0)

H<sub>ω</sub> is the notch bank and the 2nd-order gyro low-pass; H<sub>ψ</sub>
is the notch bank alone, because the heading is the integral of the notched
gyro. There is no D term (K<sub>d</sub> = 0) and no filter on the setpoint
other than the reference acceleration limit.

Implemented at 1 kHz. The integrator is a forward-Euler sum, the gyro low-pass
a bilinear 2nd-order biquad. The loop model of §8 treats them as continuous time
and leaves out the half-sample delay.

<!-- gen:gains -->
| Gain / filter | Source name | Value | Unit |
|---|---|---|---|
| Heading loop P | `YAW_ANGLE_P` | 1.5 | rad/s per rad |
| Rate P | `kp[2]` | 0.2 | output per rad/s |
| Rate I | `ki[2]` | 0.05 | output per rad |
| Rate D | `kd[2]` | 0 | not used |
| Reference acceleration limit | `YAW_REF_ACCEL` | 150 | °/s² |
| Stick rate at full stick | `MAX_YAW_RATE` | 90 | °/s |
| Yaw bias slope and knee | `YAW_BIAS_K`, `YAW_BIAS_T0` | 0.4, 0.33 | on the collective, 1.0 = 1000 µs |
| Gyro low-pass, 2nd order | `GYRO_LPF_HZ` | 50 | Hz |
| Sample rate | | 1000 | Hz |
<!-- /gen -->

Why these values is in [control.md](../control.md) ("Limits and gains" and
"Heading hold"): yaw P went from 0.1 to 0.2 against a steady drift of about
−24 °/s.

## 6. Nonlinearities

<!-- gen:limits -->
| Block | Limit | Value | Source |
|---|---|---|---|
| Heading correction | ± | 45 °/s | `YAW_CORR_MAX` |
| Rate setpoint | ± | 90 °/s | `MAX_YAW_RATE` |
| Reference ahead of the drone | ≤ | 30 ° | `YAW_LEAD_MAX` |
| Heading error, beyond which the reference is dragged | ± | 90 ° | `YAW_ERR_MAX` |
| Yaw torque, before the bias | ± | 0.2 (200 µs) | `YAW_LIMIT` |
| Integrator | ± | 0.1 (100 µs) | `I_LIMIT[2]` |
| Yaw torque under the per-motor cap | margin | 0.02 (20 µs) | `YAW_CAP_MARGIN` |
| Extra torque to hold the heading, stick centred | + | 0.04 (40 µs) | `YAW_HOLD_EXTRA` |
| Stick above which the plain limit applies | | 0.1 | `YAW_LIMIT_STICK` |
<!-- /gen -->

From the stick to the rate setpoint: the dead band, the rate limit on the
reference, the lead stop and the heading error clamp are what shape the input
(`heading_hold`):

![reference and heading correction](yaw_reference.svg)

From the rate PI to the motors: the output limit, the collective-dependent bias,
the per-motor cap with its hold extra, and the thrust compensation:

![rate PI to the motors](yaw_output.svg)

What each one does, from [control.md](../control.md) and `heading_hold`:

- The reference cannot get more than `YAW_LEAD_MAX` ahead of the drone. A knock
  is undone in full; beyond `YAW_ERR_MAX` the reference is dragged along behind.
  Headings are compared the shortest way round.
- The yaw torque (bias included) is kept `YAW_CAP_MARGIN` under the per-motor
  cap; the plain limit applies only while the yaw stick is moved. With the stick
  centred a hold extra is allowed, because a hover can need about 100 µs of yaw
  to counter a drift (flight 22).
- Anti-windup is conditional integration: the integrator is held while the yaw
  output or a motor it feeds is saturated and its next step would push further.
- Yaw thrust compensation: the collective is raised by 0.18 × the proportional
  yaw torque, capped at 0.010, so that a yaw turn does not lose lift. It is a
  feedforward from the loop output into the collective and is not in L(s).
- The yaw bias K<sub>b</sub> (T − T<sub>0</sub>) is a feedforward of the
  collective, so a hover needs almost no integrator.

The analysis in §8 and §9 is linear and holds while none of these is active.
After a full-stick turn the drone goes on turning before it stops: on the model
with the limits about 55° to the right, where there is little yaw torque left,
and about 35° to the left ([control.md](../control.md), "Heading hold"). The
linear overshoot of §9 is much smaller, so the limits are what overshoots.

## 7. Specifications and result

No specification was written down for this loop before this page. The targets
below are Ogata's rules of thumb (phase margin 30° to 60°, gain margin above 6
dB, Ms below about 2) and are **proposed**, not agreed; the rows marked "none
set" need a decision. The margins use the assumed delay (§4).

<!-- gen:spec -->
| Requirement | Target | Achieved (model) | Evidence |
|---|---|---|---|
| Phase margin | ≥ 30° (rule of thumb, proposed) | 69° nominal, 51° worst | §8, computed |
| Gain margin, upward | ≥ 6 dB (rule of thumb, proposed) | 10.9 dB nominal, 6.6 dB worst | §8, computed |
| Peak sensitivity Ms | ≤ 2 (rule of thumb, proposed) | 1.49 nominal, 2.06 worst | §8, computed |
| Heading lag in a half-stick turn | none set | 6.2 ° | §9, simulated, linear |
| Overshoot after a turn | none set | 1.1 ° (linear); about 35 to 55° after a full-stick turn with the torque limits | §9; `docs/control.md`, model with limits |
| Heading error to a 30 µs steady torque | none set | 4.0 ° peak, back in 7.74 s | §9, simulated, linear |
| Steady heading drift | 0 | the bench drift of the heading estimate was 1.5° in 90 s | `docs/control.md`, measured |
<!-- /gen -->

## 8. Frequency domain

    L(s) = G_p(s) · (K_p + K_i/s) · (A_p H_ψ/s + H_ω)

L is the loop broken at the plant input (G<sub>c</sub> G<sub>p</sub> H, with the
heading loop folded in). With the integrator of the PI and the integrator of
the heading, and no integrator in the plant, it falls off as 1/s² at low
frequency and the phase starts at −180° and rises towards −90° before the delay
pulls it down. The phase approaches −180° from above at low frequency without
crossing it, so the margins are a phase margin and one upward gain margin; there
is no downward gain margin.

![open loop Bode plot](yaw_bode.svg)

Red arrows: the phase margin (PM) is the gap between the phase and −180° at the
gain crossover; the gain margin (GM ↑) is the gap between the magnitude and 0 dB
at the −180° crossing: the gain may rise by that much. The dashed curves have
gain and delay each off by 30 %. The numbers on the plot and in the table
below come from the same computation. **The plant model has an assumed delay;
the plots say so.**

The inner rate loop on its own (the heading loop opened), for tuning the rate PI
first:

![inner rate loop Bode plot](yaw_bode_rate.svg)

<!-- gen:margins -->
| Quantity | Nominal | Worst, gain and delay each ±30 % |
|---|---|---|
| Gain crossover of L, heading and rate loop together | 1.31 Hz | |
| Phase margin | 69° | 51° |
| Gain margin upward (gain may rise by) | 10.9 dB | 6.6 dB |
| Gain margin downward (gain may fall by) | no limit | no limit |
| Peak sensitivity Ms = max 1/\|1+L\| | 1.49 (3.5 dB) | 2.06 (6.3 dB) |
| Rate loop alone (inner), crossover | 1.28 Hz | |
| Rate loop alone, phase margin | 80° | |
| Rate loop alone, gain margin up / down | 11.3 dB / no limit | |
| Heading loop bandwidth A<sub>p</sub> / 2π, and its ratio to the rate loop crossover | 0.24 Hz, 1 : 5.3 | |
<!-- /gen -->

L is broken at the plant input, so its crossover is the one of the inner loop
with the heading loop's small contribution added. Bandwidth separation (the
skill asks for the outer loop 5 to 10 times slower than the inner, and a flag
under 3): the heading loop's own bandwidth is A<sub>p</sub> / 2π, the rate
loop's is its crossover; the ratio is in the last row of the table. The margins
are good because the loop has little phase lag at the crossover (the assumed
delay of 48 ms is 23° at 1.3 Hz).

Model used: §4 (K and c fitted, T<sub>d</sub> assumed), with the three
throttle-tracked notch frequencies at the hover values (82, 164, 246 Hz). The
firmware moves them with the throttle; that is not modelled.

## 9. Time domain

![step responses](yaw_step.svg)

<!-- gen:step -->
| Response of the linear loop | Result |
|---|---|
| Half-stick turn (45 °/s for 1 s): largest lag of the heading behind the reference | 6.2 ° |
| Same: overshoot past the final reference | 1.1 ° |
| Same: time to settle within 1° after the stick returns | 2.80 s |
| Steady yaw torque step of 30 µs, stick centred: peak heading error | 4.0 ° |
| Same: time back within 1° | 7.74 s |
| Same: heading error after 11.999 s | 0.42 ° |
<!-- /gen -->

Model and controller copy, linear, no limits, a stick held for one second with
the reference acceleration limit, and a steady torque step that stands for
an imbalance of the propellers or a drag change (the 30 µs is an illustration,
not a measurement; a hover can need about 100 µs of yaw, flight 22). The
disturbance is taken out by the integrator, slowly: K<sub>i</sub> / K<sub>p</sub>
= 0.25 rad/s, a time constant of 4 s.

Not yet in a log: a replay of a yaw move through this model and controller
copy. The stick-driven yaw rate is explained only in the band of the fit
(§4); no flight has been replayed for the heading itself.

## 10. Disturbance and noise

| Input | Enters at | Effect on Y | Cost on U |
|---|---|---|---|
| D(s), drive or propeller imbalance, drag change | plant input | constant: the integrator takes it out in about 4 s (§9); `I_LIMIT[2]` 0.10 and the hold extra must cover it | steady offset in U |
| D(s), roll and pitch manoeuvres, thrust changes | plant input | not measured | not measured |
| N(s), gyro noise and vibration | rate feedback | passes through H<sub>ω</sub>; there is no D term to amplify it | not measured for yaw (roll: 4.7 µs rms above 20 Hz) |
| Heading drift of the estimate | heading feedback | 1.5° in 90 s on the bench; not known in flight | none; the heading error is not observable |

## 11. Evidence and reproduction

    python3 scripts/loop_yaw.py          # rewrite the generated blocks, diagram and figures
    python3 scripts/loop_yaw.py --check  # fail if the page no longer matches the source or the logs
    sh tests/yawhold/run.sh              # the heading hold on the host, with the limits

The gains, limits and filters are read from `src/controller.c` and
`src/main.c`; K and c are fitted from `logs/flight_30, 32, 35, 36, 37, 41, 55
and 57.csv`.

## 12. Assumptions and open points

- **Assumed:** the delay is 48 ms, the roll value. Breaks when: the real delay
  is longer; the margins in §8 fall (the ±30 % spread covers 34 to 62 ms).
  Check on the hardware: a yaw chirp, with the injected signal logged.
- **Assumed:** gain and delay each within ±30 % of the model. The fit of K
  itself moves by 25 % over the assumed delays (§4).
- **Assumed:** the damping c is a constant. Breaks when: the drag is not
  linear in the rate, which it is not at large rates.
- **Assumed:** the hover notch frequencies, and no coupling from roll and
  pitch into yaw.
- **Open:** the delay (§4) and, with it, the question whether the damping
  of 1.5 to 2.3 per second is real or the stand-in for a short delay.
- **Open:** the heading drift in flight (not measured; only the bench value is
  known) and the heading itself, which is only checked by `tests/yawhold`.
- **Open:** the targets of §7 are proposals.
- **Open:** no replay of a logged yaw move through this model yet.
