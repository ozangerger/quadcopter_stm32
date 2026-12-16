# Experiment plan: roll and pitch plant, delay, lag and gain

Status: draft, not approved, nothing built. Follows from
[roll_pitch_audit.md](roll_pitch_audit.md). Numbers marked (est.) come from the
existing logs and the model and are checked in the dry runs of §7.

## 1. Question and decision

- **Question:** the delay T<sub>d</sub>, the lag, and the gain K of roll and of
  pitch separately: T<sub>d</sub> to ±15 % (about ±8 ms), K to ±10 %, and whether
  the delay is mostly lag or mostly pure delay.
- **Decision that depends on it:**
  - Whether the pitch loop has the margin of roll (phase margin 43° on the page;
    20° if the pitch delay is 80 ms), and so whether the pitch rate gains stay
    as they are.
  - Whether the roll value of 48 ms (the audit finds 48 to 56 ms) goes into the
    page for both axes, or each axis gets its own.
  - Whether the delay predictor's 30 ms lag assumption holds.
- **Current evidence:** the audit. Roll delay identified at 48 to 56 ms from 20
  flights. Pitch: 64 to 88 ms, flat residual, half the stick excitation of roll.
  K 0.27 to 0.29 rad/s² per µs on both. The margins move most with the delay.

## 2. Model structures under test

    M1   ω(s)/U(s) = K e^(−s T_d) / s                    K, T_d
    M2   ω(s)/U(s) = K e^(−s T_d) / (s (1 + s τ))       K, T_d, τ     motor lag and a shorter delay
    M3   ω(s)/U(s) = K e^(−s T_d) / (s + c)             K, T_d, c     damping, as found on yaw

M1 is today's model. M2 adds the term that moves the upward gain margin (9 dB
to 21 dB in the audit). M3 is tested because the yaw fit needed damping; on
roll and pitch it is expected to be small. U(s) is the motor differential in µs
(`u_roll = (−m1 − m2 + m3 + m4) / 4`, `u_pitch = (m1 − m2 − m3 + m4) / 4`),
ω the gyro rate.

## 3. Excitation

| Item | Value | Why |
|---|---|---|
| Signal | logarithmic chirp, 0.5 to 25 Hz, 20 s per sweep, 3 sweeps, 1 s fade in and out | the phase slope of a 50 ms delay is 18° at 1 Hz and 180° at 10 Hz; the loop crossover is 1.75 Hz |
| Injected at | added to `out->torque[axis]` after the PID and before the mixer; one axis per run | independent of the loop disturbances; the mixer cap still applies |
| Amplitude A(f), peak | 8 µs up to 4 Hz, rising linearly to 30 µs at 22 Hz and above | keeps the rate response well above the noise in every band (§4); never above 30 µs |
| Base condition | hover by the pilot, sticks as still as possible, heading hold on, altitude hold off, predictor off | the condition the loop flies in |

The 30 µs cap is the hover activity of the controller itself: roll and pitch
output rms 7 to 10 µs, 99th percentile 33 to 40 µs (flights 55, 57).

## 4. Expected signal to noise (est.)

Gyro rms in octave bands in hover, median of 12 flights (deg/s), and the
response of the closed-loop model to the proposed amplitude at the band centre
(roll: K 0.294, T<sub>d</sub> 56 ms; pitch: T<sub>d</sub> 80 ms):

| Band centre | Gyro rms roll / pitch | A(f) | Response roll | Ratio roll | Response pitch | Ratio pitch |
|---|---|---|---|---|---|---|
| 0.7 Hz | 4.8 / 3.8 | 8 µs | 12.6 °/s | 2.6 | 13 °/s | 3.4 |
| 1.4 Hz | 6.8 / 4.2 | 8 µs | 17.6 °/s | 2.6 | 23 °/s | 5.4 |
| 2.8 Hz | 4.9 / 3.4 | 8 µs | 15.4 °/s | 3.2 | 24 °/s | 7 |
| 5.6 Hz | 1.5 / 1.0 | 10 µs | 7.3 °/s | 5 | 5 °/s | 5 |
| 11 Hz | 0.8 / 0.8 | 17 µs | 3.5 °/s | 4.3 | 3.4 °/s | 4.2 |
| 22 Hz | 1.1 / 1.2 | 30 µs | 4.4 °/s | 4.0 | 3.1 °/s | 2.6 |

The "noise" below 4 Hz is mostly the pilot and the hover corrections, which are
not correlated with the injection, so this is a conservative floor. A ratio of
3 gives a coherence of about 0.9 in one bin; the three sweeps and the
segment averaging raise it. The model gives the largest excursions as about
3° of angle (0.5 to 1 Hz) and 18 °/s of rate on roll, up to 34 °/s on pitch at 2 Hz
if the pitch delay is 80 ms (the loop is nearest its crossover there); the 3° at
0.7 Hz moves the drone sideways by about 3 cm. These are steady-state values of
the model; the chirp passes each frequency briefly. If a band falls short, the first dry run raises its amplitude;
the cap stays at 30 µs.

## 5. Operating points and data sets

| Run | Axis | Collective | Battery | Use |
|---|---|---|---|---|
| R1 | roll | about 1490 µs | above 11.9 V | estimation |
| R2 | roll | about 1520 µs | below 11.6 V | estimation, operating point |
| R3 | roll | as R1 | another pack, another day | validation |
| P1, P2, P3 | pitch | as R1, R2, R1 | as above | as above |

Six runs of about 70 s, hover, one injection per run. The assignment is fixed
now: R3 and P3 are never used for fitting. A run flown at the wrong operating
point is not reassigned; it is repeated.

## 6. Logging

- The SD log already holds what is needed: 250 Hz records with the four motor
  pulses, the gyro, and the angle, and every 1 kHz sample of both IMUs in
  `logs/imu/`. A 250 Hz record is eight samples per cycle at the top of the
  band (30 Hz), which is enough for a frequency-domain fit; a delay of 50 ms is
  read from the phase slope to well under one sample.
- The record means 4 gyro samples. It adds a delay of 1.5 ms between the gyro
  and the motor sample, which the analysis removes by using the 1 kHz IMU samples
  or by shifting; the shift is checked on the data.
- **To add:** the injected signal. Either one field in the SD record (if the
  256-byte record has room) or an event record with the start time, the axis and
  the parameters, so that the analysis regenerates the signal exactly at 1 kHz.
  A host test checks that the regenerated signal is the one the firmware applied.
  RAM is tight (RAM_D1 was 97 % full): the change must not add a buffer.
- Battery voltage and collective are already logged.

## 7. Safety and the firmware change

The change is proposed in stage 3 as a diff on a branch, not applied to the
board. It is not flashed before the user approves it and asks for it.

In the firmware, not only in the plan:

- Off at boot. Selected while disarmed (axis and on/off from the console, as the
  rig does), and then started by a switch channel that is not in use today
  (CH9 or CH10, mapped on the transmitter): the switch is the pilot's.
- Active only while armed, above lift-off (collective at least 1385 µs), the link
  is up, and the switch is high. Any of these false: the injection fades to zero
  in 0.2 s and stays off until the switch is cycled.
- Hard clamp of 30 µs. Duration limit of 80 s per start.
- Forced off when roll or pitch passes 20° (the limit the integrator uses), when
  a rate passes `MAX_RP_RATE` (150 °/s), or when a motor is within 40 µs of the
  ceiling or the floor, so that no clipped samples enter the data.
- Compiled behind `SYSID_ENABLE` set to 0; the amplitude scale is a console
  setting that starts at 0.25.

Order of the runs:

1. Host test of the generator: amplitude, ramp, abort rules, regenerated signal.
2. Bench, props off, armed at the hover collective: the motor pulses vary by the
   injected amount; the abort rules trigger when forced.
3. Hover at scale 0.25, 20 s: coherence and the response against §4.
4. Full scale; then R1 to P3.

Who: the pilot holds SwA (up stops the motors), a second person watches the
battery. The run stops at once on SwA, and the drone is not flown below 11.0 V (proposed; the existing low-voltage limit decides).

The rig (single axis, [rig_test.md](../rig_test.md)) is not used for the model: its
inertia and friction are not the free quad's. It can be used for step 2 with props
on only if the bench check with props off is clean.

## 8. What would make this fail

| Risk | Sign in the data | What is done |
|---|---|---|
| Clipping at the ceiling (the motors reach 1700 µs in hover now) | motor samples at the cap, the injection forced off | exclude those samples; repeat the run if more than 10 % are lost |
| Low coherence below 3 Hz (pilot motion) | coherence below 0.7 | rely on 2 to 15 Hz for T<sub>d</sub> and τ; K from the gain there |
| Cross coupling roll to pitch | coherence of the other axis with the injection | report it; bound it |
| Injected signal not what the analysis assumes | cross-correlation peak of the regenerated signal and the motor differential off zero | fix the time alignment first; do not fit |
| Gyro notch and low-pass at 62 and 82 Hz shape the response | phase above 20 Hz | fit up to 25 Hz; the notches are in the model |
| Operating point drifts during a run | collective or voltage trend | note it; compare halves of the run |

## 9. Analysis (stage 6)

1. Frequency response from the injection to the gyro and to the motor
   differential, G(f) = S<sub>inj,ω</sub> / S<sub>inj,u</sub>, averaged over the three sweeps
   and segments, with the coherence. This is exact in closed loop, because the
   injection is independent of the disturbances.
2. Fit M1, M2, M3 to G(f) in 1.5 to 25 Hz, weighted by the coherence; confidence
   intervals by bootstrap over the sweeps.
3. Compare: residual, the interval of each parameter, and the criterion that
   penalises terms.
4. Validate on R3 and P3 by simulating ω from the logged motor differential
   (the output of the model, not one step ahead), and report the fit.
5. Operating points: the parameters of R1, R2 and P1, P2 side by side.
6. Recompute the margins and the step of the roll and pitch page with the new
   values and intervals (`scripts/loop_roll_pitch.py`).

## 10. Acceptance

| Check | Accept when |
|---|---|
| Coherence in 2 to 15 Hz | above 0.9 |
| T<sub>d</sub> interval | half-width below 15 % of the value, away from the grid limits |
| K interval | half-width below 10 % |
| Validation fit (R3, P3) | above 80 % in the band, residual not correlated with the input |
| Operating points | the parameters of the two points agree within their intervals, or the dependence is stated |

If pitch and roll agree within their intervals, one model serves both and the
page keeps one loop; if not, the page gets a Roll and a Pitch column.

## 11. Products

- `docs/identification/roll_pitch_model.md`: the model card, generated.
- The experiment record: the plan as flown, what differed, the files.
- The roll and pitch page: §4 and §8 regenerated.
- `scripts/` analysis: the frequency-response estimate, the fit, the validation.
- A lesson in the notes if something here applies beyond this drone.
