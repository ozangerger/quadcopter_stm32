# Roll and pitch plant model: audit

Date: 2026-12-16. Command: `python3 -I scripts/audit_roll_pitch.py` (about a
minute). Model audited: G<sub>p</sub>(s) = K e<sup>−s T<sub>d</sub></sup> / s of
[loops/roll_pitch.md](../loops/roll_pitch.md), K = 0.27 rad/s² per µs, T<sub>d</sub> = 48 ms.

## 1. What the model rests on

| Parameter | Value | Status | Evidence |
|---|---|---|---|
| K, roll | 0.27 rad/s² per µs | fitted | flights 23, 24, 30; roll fit explains 98 % of the stick-driven rate |
| T<sub>d</sub>, roll | 48 ms (lag and dead time lumped) | fitted | same flights |
| K, T<sub>d</sub>, pitch | roll values used | **assumed** | the pitch fit on the same flights was weak (11 %, K 0.28, 36 ms) |
| Split of T<sub>d</sub> into lag and delay | not split | **not identified** | the predictor assumes a 30 ms lag, `PRED_TAU` |
| K against collective, battery, temperature | constant | **not identified** | physics says K grows with the collective; not measured |
| Notch phase near the crossover | hover frequencies, fixed | **assumed** | the firmware moves the notches with the throttle |
| Attitude estimate (accelerometer correction) | integral of the notched gyro | **assumed** | gain 0.1 in flight, not modelled |
| Disturbance and noise spectra | none | **not identified** | |

## 2. Sensitivity of the margins

Nominal loop: phase margin 43°, upward gain margin 9.1 dB, Ms 1.69. One
parameter changed at a time (the proposed targets are PM ≥ 30°, GM ≥ 6 dB,
Ms ≤ 2):

| Change | Phase margin | Gain margin up | Ms |
|---|---|---|---|
| K × 0.7 / × 1.3 / × 2.0 | 42° / 40° / 26° | 12.2 / 6.8 / 3.1 dB | 1.48 / 2.03 / 3.76 |
| T<sub>d</sub> 24 ms | 58° | 13.2 dB | 1.30 |
| T<sub>d</sub> 36 ms | 50° | 11.1 dB | 1.45 |
| T<sub>d</sub> 60 ms | 35° | 7.2 dB | 2.06 |
| T<sub>d</sub> 72 ms | 28° | 5.5 dB | 2.63 |
| T<sub>d</sub> 96 ms | 12° | 2.3 dB | 5.89 |
| lag 30 ms + delay 18 ms (same 48 ms) | 44° | 14.7 dB | 1.54 |
| lag 20 ms + delay 28 ms | 43° | 11.4 dB | 1.61 |
| lag 40 ms + delay 8 ms | 44° | 21.2 dB | 1.47 |

The delay moves the margins most: ±50 % of T<sub>d</sub> is 58° to 28° of phase
margin; ±30 % of K is only 42° to 40°. The split between lag and delay hardly
changes the phase margin but changes the upward gain margin from 9 dB to 21 dB,
so the pure-delay model is conservative for the gain margin.

## 3. What the existing logs contain

20 usable 250 Hz logs (flights 30 to 57; flight 47 has no battery reading and is left out). The stick
excitation in the 0.3 to 5 Hz band is 1.0 to 2.5° rms on roll and 0.7 to 1.4° on
pitch (2.5° in flight 42), so pitch has about half the excitation of roll. The
collective was 1445 to 1544 µs (5th to 95th percentile, median 1477 to 1522) and the
battery 11.4 to 12.2 V: a narrow operating range. K should change by about
10 % over it if thrust grows with the command squared (an estimate, not measured).

## 4. What the existing logs can identify

Instrumental-variables fit of d(rate)/dt = K u(t − T<sub>d</sub>) per axis (no damping,
no lag, band 0.3 to 10 Hz, stick setpoint as the instrument), over all 20 flights,
delay scanned in steps of 8 ms:

| Axis | T<sub>d</sub> (best) | K | Residual at best | T<sub>d</sub> 5 to 95 % (bootstrap over flights) | K 5 to 95 % |
|---|---|---|---|---|---|
| roll | 56 ms | 0.294 | 0.086 | 56 ms (grid step 8 ms) | 0.275 to 0.312 |
| pitch | 80 ms | 0.294 | 0.167 | 64 to 88 ms | 0.238 to 0.312 |

Roll: the residual has a clear minimum between 48 and 64 ms, so the delay **is**
identified, and agrees with the 48 ms of the model within one or two grid
steps; K is 9 % higher. Pitch: the residual is flat from 64 to 112 ms, and the
best value (80 ms) is far from the 36 ms of the earlier fit and from the roll
value. Neither fit says that pitch is slower; the pitch estimate has half the
excitation and a flat minimum.

Operating point: splitting the flights by collective or battery (10 flights each)
changes K by 7 to 8 % on roll and by 12 to 22 % on pitch. On roll K is higher at
the lower collective, the opposite of the physics; on pitch it is lower. The
intervals overlap; no dependence is resolved.

Margins at these values, with the roll model structure:

| Case | Phase margin | Gain margin up | Ms |
|---|---|---|---|
| roll, K 0.294, T<sub>d</sub> 56 ms | 37° | 7.1 dB | 2.05 |
| pitch, T<sub>d</sub> 64 ms (lower bound) | 31° | 5.9 dB | 2.41 |
| pitch, T<sub>d</sub> 80 ms | 20° | 3.6 dB | 3.74 |
| pitch, T<sub>d</sub> 88 ms (upper bound) | 15° | 2.6 dB | 5.15 |

Pitch has flown, so a pitch loop with 20° of phase margin would be at the edge
of what the flights show. The estimate is more likely to be inflated by the weak
excitation than the loop to be that close to instability. It is not settled.

## 5. Priorities

1. **Pitch delay and gain** (largest effect, weakest evidence). The existing logs
   cannot settle it: pitch needs more excitation. The 250 Hz log is enough for a
   frequency-domain fit up to about 30 Hz, and the 1 kHz IMU samples are already in `logs/imu/`.
2. **Roll delay.** Identified at 48 to 56 ms; narrow it with the same experiment and
   confirm it is the same on both axes.
3. **Lag against delay.** Matters for the upward gain margin (9 dB to 21 dB) and for
   the delay predictor.
4. **K against the operating point.** The flown range is narrow; do it once the
   delay is settled, with runs at two collectives and two battery voltages.
5. Notch phase and the attitude estimate: not quantified here; check by comparing
   the measured response with the model near the crossover.

## 6. Next step

An experiment plan for the pitch (and roll) axis: injected chirp after the rate PID,
0.3 to 25 Hz, in hover, with estimation and validation runs on different batteries:
[roll_pitch_experiment_plan.md](roll_pitch_experiment_plan.md). It needs a firmware
change (the injection and a record of it) that has to be proposed and approved
before anything is flashed.
