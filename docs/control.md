# Flight control design

Decisions for frame layout, mixing, estimation and the control loops. Hardware
and pins are in [hardware.md](hardware.md), calibration in
[calibration.md](calibration.md). Block diagrams, drawn from the source by
[`gen_system_diagram.py`](../scripts/gen_system_diagram.py),
[`gen_attitude_diagram.py`](../scripts/gen_attitude_diagram.py) and
[`gen_detail_diagrams.py`](../scripts/gen_detail_diagrams.py): the whole
controller in [system_loop.svg](system_loop.svg), with the parts in detail:
the roll and pitch loops ([attitude_loops.svg](attitude_loops.svg)), the yaw
heading hold ([heading_hold.svg](heading_hold.svg)), height help from the
vertical acceleration and climb rate ([height_help.svg](height_help.svg)) and
the altitude hold, which is disabled in this build
([altitude_hold.svg](altitude_hold.svg)). The roll and pitch loop and the yaw loop
have full loop pages with plant model, margins and step response:
[loops/roll_pitch.md](loops/roll_pitch.md) and [loops/yaw.md](loops/yaw.md).

## Frame layout: X

- X configuration: forward points between two arms.
- FC mounted with its arrow pointing forward, so board axes = body axes. Only
  the IMU-to-board mappings apply (measured on the bench, see hardware.md).

### Axes and sign convention (FRD)

| Axis | Direction | Positive rotation      |
|------|-----------|------------------------|
| x    | forward   | roll: right side down  |
| y    | right     | pitch: nose up         |
| z    | down      | yaw: nose right (CW seen from above) |

### Motor numbering and spin

Numbered clockwise from front-right, seen from above. Props alternate
CCW-CW-CCW-CW around the frame, so diagonals share a direction.

```
           front
   M4 (CW)       M1 (CCW)
        \         /
         [ FC ↑ ]
        /         \
   M3 (CCW)      M2 (CW)
```

### Mixer

T = throttle, R/P/Y = roll/pitch/yaw commands from the rate loop. A CCW motor
twists the frame CW (yaw +).

| Motor | Position    | Spin | T | R  | P  | Y  |
|-------|-------------|------|---|----|----|----|
| M1    | front-right | CCW  | 1 | −1 | +1 | +1 |
| M2    | rear-right  | CW   | 1 | −1 | −1 | −1 |
| M3    | rear-left   | CCW  | 1 | +1 | −1 | +1 |
| M4    | front-left  | CW   | 1 | +1 | +1 | −1 |

Output pads S1–S4 drive M1–M4 directly; there is no mapping table in the firmware,
so the ESC signal leads have to match (they were found mirrored and swapped on
2026-12-12).

Saturation: if any motor would go above the per-motor ceiling (1700 µs,
`CTRL_MOTOR_MAX`) or below idle, throttle is shifted (and if needed R/P/Y
scaled down) so the attitude correction is kept. Holding attitude has priority over
holding thrust. The ceiling is in the mixer, not only in the output clip: in flight
19 motor M1 sat on a clip for almost half the time and lost its roll/pitch authority.

Yaw bias: the CCW pair has to run faster than the CW pair to hold yaw, and the gap
grows with thrust. A constant `0.40 × (collective − 0.33)` is added to the yaw torque
(about 28 µs at 1400 µs, 68 µs at 1500 µs, 85 µs at 1540 µs), fitted to flights 15–18.
The integrator only trims the rest. The log's `tq_y_us` includes the bias.

Anti-windup (all three integrators, conditional integration): an integrator is held for a
step when its next increment would push further into a saturated output, and it may still
unwind. Saturated means a motor the mixer holds at the ceiling or at idle (the motor with the
largest or smallest correction when the collective cannot be kept, or both ends when the
corrections are scaled), or the yaw torque limited by the per-motor cap or by `YAW_LIMIT`.
Each integrator also stays within its own limit. It only runs while armed, with the throttle
request (after battery compensation) at 1390 µs or more and roll and pitch each within 20°;
otherwise it is reset to zero. In rig mode it runs from 1200 µs without the tilt condition, and
not at all with the rod along an arm.

Yaw limit near the cap: the yaw torque (bias included) is kept 20 µs under the per-motor
cap after the roll and pitch corrections, so a clockwise turn cannot push M1 and M3 into
the cap and cost collective (flight 21, 28.0–28.5 s: the motor average fell 20–45 µs). The
bias itself is never limited.
At hover (1500 µs) a clockwise turn is limited to about 60 µs above the bias; a
counter-clockwise turn is not limited there. The limit only applies while the yaw stick is
past 10%: with the stick centred the controller may go 40 µs beyond it to hold the heading
(flight 22: the plain limit stopped it from countering a −40 °/s drift at 1520 µs, where the
hover needs about 100 µs of yaw, and the quad spun).

Tilt compensation: a tilted quad loses vertical thrust (T·cos tilt). The collective is
raised by `0.37 × (1/cos(tilt) − 1)` (tilt from the roll and pitch estimate), capped at
30 µs and only above the lift-off throttle (about 1385 µs). 1% more thrust is about 3.7 µs
(measured in flight 24: 2.7 mg per µs, 0.27% per µs near hover), so 10° of tilt adds about 6 µs, 20° about 23 µs. The log's
`thr_us` is the stick collective and does not include it.

Yaw thrust compensation: lowering the CCW pair for a yaw turn loses a little net
thrust, because that pair is on the steeper part of the thrust curve. The collective
is raised by `0.18 ×` the proportional yaw torque (negative yaw torque adds), capped
at ±10 µs. The factor is scaled from the measured thrust sensitivity.

## Frame and rough numbers

F450: 450 mm motor-to-motor diagonal, 225 mm from centre to each motor. The
numbers below are estimates, assuming 2212-class 1000 kV motors (~55 g) with
10×4.5" props on 3S. They are only for picking safe first values; real values
come from the rig and logs.

| Quantity                        | Estimate                                     |
|---------------------------------|----------------------------------------------|
| All-up weight                   | ~1.2 kg (frame 280 g, battery ~450 g, motors 220 g, ESCs 100 g, rest ~150 g) |
| Max thrust per motor            | ~800 g → ~3.2 kg total, thrust/weight ~2.7   |
| Hover thrust per motor          | ~300 g, around 50–60% command (thrust ≈ command²) |
| Hover current                   | ~15–20 A total → ~13–16 min on 80% of 5500 mAh |
| Roll/pitch arm (X, 225·sin45°)  | 0.159 m                                      |
| Roll/pitch inertia              | ~0.011 kg·m²                                 |
| Yaw inertia                     | ~0.02 kg·m²                                  |
| Roll accel per 0.1 rate-loop output | ~55 rad/s²                               |

The motors and props are large and SimonK updates at 400 Hz, so motor response
is slow (roughly 50–80 ms). That limits how fast the rate loop can be tuned:
expect a much softer tune than on a small racing quad.

### Limits and gains

Units: rate-loop output is the per-motor command change on a scale where 1.0 =
1000 µs, rates in rad/s, angles in rad. So rate P is in output per rad/s, I in
output per rad, D in output per rad/s². The defaults are `FIRST_GAINS` and the
constants at the top of `src/controller.c`.

| Item                          | Value                          |
|-------------------------------|--------------------------------|
| Stick dead band               | ±8 µs around 1500 µs           |
| Max angle (angle mode)        | 30°                            |
| Max roll/pitch rate setpoint  | 150 °/s                        |
| Max yaw rate setpoint         | 90 °/s                         |
| Angle loop P                  | 3 (rad/s per rad)              |
| Angle feedforward             | 0.45                           |
| Roll/pitch rate P             | 0.040                          |
| Roll/pitch rate I             | 0.04                           |
| Roll/pitch rate D             | 0.0005                         |
| Yaw rate P                    | 0.2                            |
| Yaw rate I                    | 0.05                           |
| Yaw rate D                    | 0                              |
| Roll/pitch I limit            | ±0.05 (50 µs)                  |
| Yaw I limit                   | ±0.10 (100 µs)                 |
| Yaw output limit (before the yaw bias) | ±0.2 (keeps yaw from starving roll/pitch) |

Why these values: roll/pitch D was off after it amplified a 40 Hz pitch
vibration. It came back at a small 0.00025, which the model under "Motor lag"
predicts adds a little phase margin, and is 0.0005 since flight 43; if the
motors run warm or buzz, go back to 0.00025. 0.0005 before the notches (flight 33) flew fine but put 9–13 µs rms of noise above 20 Hz on the
motor commands, against 3 µs without D. Yaw P went from 0.1 to 0.2 against a steady drift of about −24 °/s.
The roll/pitch I limit covers a centre of gravity about 1.5 cm toward the
rear-right. The model estimate for roll/pitch P was ~0.02 (a ~10 rad/s loop with
this motor lag). Rig tuning raises P until it just starts to oscillate, backs
off, then adds D, then I; gains changed on the rig last until reboot.

Yaw needs a higher gain because yaw torque comes only from prop drag: about
3 rad/s² per 0.1 output, against ~55 rad/s² for roll.

### Delay predictor (disabled)

A second controller set for roll and pitch, flown in flights 44 to 48. It is
disabled (`PREDICTOR_ENABLE 0` in main.c) since the rear-left ESC failed in
flight 48, so flight and rig mode both use the controller described above. The
cause of that failure was mainly a faulty solder joint on a thin wire at the motor
plug; the predictor stays disabled until it has been validated with extensive
tests. When enabled, it applies in flight only:

| Item               | Rig mode   | Flight    |
|--------------------|------------|-----------|
| Angle loop P       | 3          | 3.23      |
| Rate P             | 0.040      | 0.0508    |
| Rate I             | 0.04       | 0.0989    |
| Rate D             | 0.0005     | 0.00043   |
| I limit            | ±0.05      | ±0.07     |
| Stick feedforward  | 0.45       | 0.45      |
| Predictor          | none       | 30 ms     |

The predictor integrates the model of "Motor lag" (270 rad/s² per unit of
command, 30 ms lag) over the commands already sent, to get angle and rate 30 ms
ahead. The P terms use these; the integrator and D use the measured values. It
is fed with the command left after the mixer's limits, less the integrator, so a
centre of gravity offset is not predicted as rotation. It is empty while the
motors are not driven.

Gains and predictor go together: the higher gains without the predictor have
little margin (in the model, phase margin 18° against 29° with it, on the slower
pitch fit).

In simulation ([`scripts/predictor_study.py`](../scripts/predictor_study.py),
host test `tests/predictor/run.sh`): 27% less pitch error replaying flight 42,
19% on roll, 24% on the sticks-still error of flights 23-43. Flight 44 flew well
with it, but had too little time on the other set to measure the difference. The
log header holds the gains that flew. Up to flight 44 it always held the rig-mode
ones, and `rc_ch8` showed which set was on.

## Motor lag

Fitted to flight data (flights 23, 24 and 30, hover, roll and pitch), for
tuning offline with [`scripts/tune_attitude.py`](../scripts/tune_attitude.py):

    d(body rate)/dt [rad/s²] = K × motor differential [µs], Td later
    K = 0.27        Td = 48 ms

The motor differential is (−M1−M2+M3+M4)/4 for roll and (M1−M2−M3+M4)/4 for
pitch. Td is motor lag and dead time together. K is about half the estimate in
the table above.

How far to trust it:

- The fit uses only the response to stick inputs, because the loop feeds gyro
  disturbances back into the motors and biases a direct fit. Roll: the model
  explains 98% of the stick-driven part. Pitch: the sticks moved it too little
  for a good fit (11%, K 0.28, 36 ms), so the roll figures are used for both.
- Fed with the stick inputs alone, the model and controller explain 64–85% of
  the flown roll rate and 50–62% of pitch (0.3–5 Hz).
- The script's copy of the controller reproduces the logged motor commands
  (correlation 0.94–1.00).
- Its gain comparisons replay the disturbances of past flights and assume they
  do not change with the gains. They are predictions until flown.

## Control structure

```
sticks ─> angle loop,  ─> rate setpoint ─> rate PID ─> yaw bias/limit ─> mixer ─> S1–S4
          heading hold
              ▲                             ▲                            ▲
       attitude estimate              filtered gyro                  throttle
                                                                         ▲
                              CH3 ─> curve ─> altitude hold ─> battery compensation
```

### Rate loop (inner, 1 kHz)

- PID per axis on body rates, from the notch-filtered and low-passed gyro.
- D computed on the measured gyro rate, not the error (no setpoint kick), with a
  first-order 50 Hz low-pass. All D gains are zero at present.
- I is clamped, and reset to zero while throttle is low / not airborne.
- Only the yaw output is clamped (±0.2); roll and pitch are limited by the mixer.

### Angle loop (outer, 1 kHz, roll and pitch)

- P controller on the angle error, plus feedforward: 0.45 × the rate of change of
  the angle setpoint (10 Hz low-pass), so a stick move does not have to wait for
  an angle error to build up. The sum is limited to ±150 °/s. It was 0.6 up to
  flight 42: there, quick pitch moves (about 14.5°) went 1.1° past the command.
  The model of "Motor lag" (which predicts 1.3° at 0.6) gives no overshoot at
  0.45, and 0.40 s instead of 0.35 s to reach 90% of the move.
- Roll and pitch rate P went from 0.035 to 0.040 and D from 0.00025 to 0.0005
  at the same time. In the model the two changes together give no overshoot,
  0.41 s to 90%, and about 8% less angle error replaying flight 42; the motor
  correction grows by about 1.3 µs rms, mostly from D. Flight 43 flew well,
  motors no warmer than before, ripple above 20 Hz 4.7 µs (3–4 before). It had
  no quick pitch moves, so the overshoot is still to be checked in flight.
- Roll/pitch sticks set the target angle, max 30°.
- Yaw: heading hold (below).

### Heading hold (yaw)

The yaw stick moves a heading reference and the drone follows it:

    yaw rate setpoint = rate of the reference + 1.5 × (reference − heading)

- The reference turns at the stick rate (max 90 °/s), speeding up and slowing
  down at 150 °/s². The correction is limited to ±45 °/s.
- Headings are only compared as the shortest way round (−180…180°), so full
  turns and the ±180° wrap need no special case.
- The stick cannot push the reference more than 30° ahead of the drone. A knock
  is undone in full; if the drone is turned more than 90° away, the reference is
  dragged along 90° behind.
- Below lift-off (collective under 1385 µs) the reference is the current heading
  and the stick sets the rate directly, so the hold starts from wherever the
  drone lifts off. The same applies when yaw is off (rig mode).
- The heading is the attitude filter's yaw: relative, from the gyro only. It
  drifted 1.5° in 90 s on the bench; drift in flight is not known.
- After a full-stick turn the drone goes on turning before it stops: on the
  model about 55° to the right, where there is little yaw torque left, and about
  35° to the left, coming back 10°. Smaller stick inputs overshoot less.

Host test: `tests/yawhold/run.sh`.

### Modes

- **Angle (self-level)**: the only attitude mode.
- **Altitude hold**: a switch on CH7, on top of angle mode (see below). Disabled at present.
- **Acro (rate)**: not implemented. Sticks would set the rate loop setpoint directly.

### Throttle

From CH3 through a two-slope curve: armed idle (1150 µs) at the bottom of the
stick, 1460 µs at 55% of the travel, and 1650 µs at full stick (a reference at
11.1 V; the battery compensation scales it). Hover (about 1550 µs at the
reference) is near 76% of the stick. The upper slope is about 44 µs per 100 µs of
stick. It was 1590 µs at full stick until flight 36, which put hover near 86%.
The motors are still limited to 1700 µs each; near the limit the mixer lowers the
collective to keep roll and pitch authority. With altitude hold on, the hold adds its correction to this value, and
the battery compensation is applied to the sum.

Battery compensation: the throttle above idle is multiplied by `(11.1 V / V)^1.6`
(limited to 0.75–1.25, voltage filtered over 2 s while armed), so the hover stays at the
same stick position as the pack sags and full stick gives the same thrust. Fitted from
flights 19 and 20: hover about 1450–1460 µs at 12.2–12.5 V and 1520–1540 µs at 11.0–11.1 V.
The log's `thr_us` is the compensated collective; the yaw bias is fitted on the
uncompensated one, so it follows the thrust, not the voltage.

## Attitude estimation

- Mahony complementary filter on a quaternion, 1 kHz, fed with both IMUs
  averaged (below). IMU2 alone also runs its own copy for the flight log.
- Gyro integrated after bias removal (see calibration.md) and the notch filters.
- The accelerometer (15 Hz 2nd-order low-pass) corrects roll/pitch drift. Gain
  1.0 on the ground and 0.1 from a 1300 µs throttle request, because in flight
  the accelerometer cannot see a real tilt well.
- The correction is ignored when the filtered |accel| is outside 1 g ± 0.25 g.
- No magnetometer: the heading is relative and drifts slowly (see heading hold).
- Level trim from calibration is applied to the output angles.

### Two IMUs and fallback

`src/estimation/imu_fusion.c`, PC test `tests/imufusion/run.sh`.

- IMU2 is turned into IMU1's axes by a fixed rotation (about -0.76, -0.17,
  -0.09 deg around x, y, z: how the two are soldered, measured in flight 41).
- Each has its own gyro bias removed. Gyro and accelerometer are then averaged;
  the controller, attitude filter, altitude hold and logs all use that.
- A faulty IMU is left out and the other carries on alone, whichever it is.
  A doubtful sample is skipped at once; it becomes a fault after:

| Fault | Detected by | Latched after |
|---|---|---|
| not answering | SPI transfer fails | 5 ms |
| invalid data | a value of -32768, or all zeros / all ones | 20 ms |
| frozen | the same 12 bytes | 50 ms |
| no new samples | data-ready flag not set | 20 ms |

- A faulty IMU stays out while armed. Disarmed, it comes back after 1 s of good data.
- If both answer normally but differ (gyro by over 20 deg/s for 200 ms, or
  accelerometer by over 0.5 g for 500 ms; flight 41 peaked at 11 deg/s and
  0.29 g), one is dropped. Two sensors cannot outvote each other, so this is a
  judgement: on the ground the one reading about zero is kept; for the
  accelerometer the one nearer 1 g; otherwise the less noisy one, and if that
  does not decide it, IMU1.
- Arming: allowed with one IMU faulty or missing (the blue LED blinks at 10 Hz,
  the console says which), refused while the two disagree. With no usable IMU
  there is no estimate; armed, the quad disarms after 20 ms.
- Falling back from two IMUs to one shifts the accelerometer by half the
  difference between them (about 0.35 deg of roll on this board); the accel
  correction takes that in over several seconds.

## Timing

| Task                                    | Rate       |
|-----------------------------------------|------------|
| IMU read (polled SPI on the 1 ms tick)  | 1 kHz      |
| Estimator, angle loop, rate PID, mixer  | 1 kHz      |
| Motor PWM update                        | 400 Hz     |
| iBUS frames                             | ~143 Hz    |
| Battery voltage                         | 50 Hz      |
| Flight log sample                       | 50 Hz      |
| Barometer pressure                      | 32 Hz      |

## Filtering

- Gyro, first: three notch filters at f1, 2·f1 and 3·f1 (Q = 3), where the motor
  frequency follows the throttle before battery compensation: f1 = −121.9 +
  0.1331 × µs (Hz), limited to 30–110 Hz and updated every 10 ms. Compensation
  raises the motor throttle as the pack sags while the motor speed stays, so the
  throttle sent to the motors would place the notches too high on a drained
  pack. The slope is from the raw capture of flight 10; the offset is fitted to
  the hover peaks of flights 23–35 (11.3–12.3 V, typical error 1 Hz). The
  attitude filter uses the gyro at this point.
- Gyro, roll and pitch: one more notch, fixed at 62 Hz (Q = 3). A pitch
  vibration stays near 62–64 Hz whatever the throttle (1 kHz captures of
  flights 10 and 11, SD and RAM logs up to flight 33), likely a frame
  resonance. The attitude filter gets this too.
- Gyro, then, for the rate loop only: 2nd-order low-pass at 50 Hz (was 80 Hz until
  flight 18).
- D term: first-order low-pass at 50 Hz.
- Accelerometer: 15 Hz 2nd-order low-pass for the attitude filter.
- Logs are kept in RAM ([flight_log.md](flight_log.md)); writing them to the
  microSD card is not done yet ([handoff.md](handoff.md)).

## Safety

`src/arming.c` (arming and limits) and `src/controller.c` (stabiliser).

| Condition                                      | Action                         |
|------------------------------------------------|--------------------------------|
| SwA (CH5) moved from up to down, with link OK, throttle stick ≤ 1050, gyro calibrated, roll and pitch within 25°, no calibration or motor test running, VBAT ≥ 10.5 V | arm |
| SwA up                                         | disarm                         |
| No iBUS frame for 100 ms, or throttle channel below 950 µs (receiver failsafe) | disarm |
| Tilt past 45° for 0.1 s                        | disarm                         |
| Roll or pitch rate above 250 °/s               | disarm                         |
| No controller step for 20 ms (gyro data lost)  | disarm                         |
| Main loop stalled for 100 ms                   | outputs to 1000 µs, disarm     |
| Firmware frozen for 1 s                        | hardware watchdog resets       |
| Armed, throttle stick ≤ 1050                   | outputs 1000 µs, stays armed   |
| VBAT < 3.5 V/cell (10.5 V) for 2 s             | red LED blinks slowly          |
| VBAT < 3.3 V/cell (9.9 V) for 2 s              | red LED blinks quickly         |

- After a refusal, a disarm or a link loss, SwA has to go up again first.
- Armed with the stick up, the controller drives M1–M4 (= S1–S4): average
  1150–1650 µs from the stick (reference at 11.1 V), each motor limited to
  1150–1700 µs (limits raised from 1400/1500 on 2026-12-12 so the quad can lift,
  and from 1550/1650 after flight 25, when the hover reached the old ceiling and
  the quad could not climb).
- The low-battery warning stays until disarmed. It never disarms or cuts
  throttle. With no battery reading, arming is allowed only with a USB console
  (bench). `ESCCAL!` is refused while a battery is detected. Console key `v` shows
  the voltage. Calibrated and checked 2026-12-12: matches a multimeter at 11.9 V,
  reads 0 V unplugged.
- The watchdog starts at the first arm. `DFU!` then resets first, because only a
  reset stops it.
- Disarmed, the outputs send 1000 µs from boot so the ESCs can arm.
- Blue LED blinks fast while armed.
- The receiver takes about 3 s to report a switched-off transmitter, so SwA is
  the way to stop.
- Rig mode (`RIG!`, [rig_test.md](rig_test.md)): one axis driven (or roll and
  pitch with the rod along an arm), gains adjustable, run log. Same tilt and rate
  cut-offs as in flight.
- Console key `m` shows each motor's difference from the average, armed or not.
  A 20° tilt asks for about 35 µs per motor from the P terms.

### Bench checks (2026-12-12, props off)

- All four motors: arm, throttle, disarm, refusal with high throttle and
  link-loss disarm.
- Controller-driven outputs, battery out: motor commands, stick-low override,
  tilt disarm (the limit then was 70° for 0.5 s) and `DFU!` flashing with the
  watchdog running. Same day, battery in: all four motors ran from the controller.
- Preview check, battery out: tilt right and nose down, roll, pitch and yaw
  sticks, and turning the frame by hand all raised the expected motors (bring-up
  step 2 passed). With the throttle at zero the mixer still lifts the average to
  make room for a correction (about 1260 µs at full yaw stick, with the gains of
  that day), which is why stick at the bottom overrides the controller.

## Bring-up order

1. Props off, USB motor test: spin each output alone and record position and
   direction. S1–S4 must be M1–M4: swap ESC signal leads if not. Reverse a motor
   by swapping two motor wires.
2. Props off, battery out: tilt by hand and watch the motor commands on the
   console in angle mode. The controller pushes back against the tilt:
   - right side down → right motors M1 and M2 rise;
   - nose down → front motors M1 and M4 rise;
   - yaw-right stick → CCW motors M1 and M3 rise.

   This checks every sign in the estimator, controller and mixer.
3. Single-axis rig (rod through the roll axis): tune roll rate P → D → I.
   Repeat for pitch. Yaw on a string.
4. Tethered low hover in angle mode, over grass.

## Open

- Real all-up weight and motor model, to check the estimates above.
- Final gains: from the single-axis rig and logs.
- Link-loss failsafe: the plan was to level, descend slowly and then disarm. Now
  it disarms at once, also in flight.
- Low-battery landing below 9.9 V: now only the LED warning.
- Buzzer (none fitted).

## Height help in manual flight (switch SwD on CH8)

The stick still sets thrust. On top of it, the vertical acceleration the throttle
did **not** ask for is cancelled, and the climb rate is damped
([src/estimation/vert_assist.c](../src/estimation/vert_assist.c), host test
`tests/vertassist/run.sh`):

    expected   = 0.0265 m/s^2 per us x (collective - 1540 us), motors lagging 50 ms
    unexpected = measured - expected, first-order 1 Hz
    damping    = 40 us per m/s x climb rate, at most +-25 us
    correction = -unexpected / 0.0265 - damping, at most +-60 us

The collective is the stick's plus the correction, both at the battery reference
voltage. The measured acceleration is the altitude hold's (accelerometer through
the attitude, 10 Hz, less the bias its barometer observer estimates).

- A stick change is expected, so thrust follows the stick at once. A stick held
  off hover settles to a climb speed of (stick - 1540) / 40 m/s, up to 25 us off
  hover (0.6 m/s); further off, the damping is at its limit and speed builds as
  without the help. It damps speed only: it does not return to a height.
- The climb rate is the altitude hold's estimate. The correction starts from zero
  when it engages.
- Engages after 1 s above 0.80 m with the stick collective above 1470 us, altitude
  hold off, tilt under 30 deg and a fresh barometer. Releases below 0.45 m, with
  the stick under 1450 us (coming down to land), with the switch off or when one of
  the other conditions goes; the correction then runs out over 1 s. Motors off:
  at once.
- In the log, `alt_hold` 3 = on, 4 = running out, with the correction in
  `alt_dthr_us`; `rc_ch8` is the switch. `thr_us` includes the correction.
- 1540 us and 0.0265 are measured (flights 36-44 and 24). Without the damping it
  was flown in flights 52 and 53: the correction stayed within -10..+14 us and the
  pilot felt no help, because a climb or sink at steady speed has no
  acceleration to cancel.
- **With the damping, flight 54:** 15 s with the stick untouched, height within
  156-187 cm and climb rate 5 cm/s rms. Without the help, 5 s stretches with a
  still stick (flights 42-54) spanned 55 cm typically, 15 cm/s rms. Correction
  -2..+22 us, no bobbing. Stick 17-24 us under hover sank at 0.4-0.6 m/s.
- Simulated (vertical only, air drag and pilot
  guessed, barometer noise and disturbances from flights 42-53), stick left at
  hover for 10 s: height error 15 cm, against 66 cm without the damping.
- Barometer jumps move the climb rate. In flights 36-53 they lasted 40 ms
  typically and 220 ms at most; the 25 us limit is for them.
- Releasing while descending gives back the thrust the damping added, so the sink
  speeds up: by the amount the stick is under hover. Add throttle before touchdown.
- Risk: it gates on the barometer height. A barometer that reads high on the
  ground would let it add thrust there with the stick above 1470 us.

## Altitude hold (barometer + accelerometer)

**Disabled** (`ALT_HOLD_ENABLE 0` in main.c) since the rear-left ESC failed in
flight 48: the CH7 switch does nothing. The height estimate still runs, for the
logs and the height help.

Code: [src/estimation/alt_hold.c](../src/estimation/alt_hold.c), driver [src/drivers/baro.c](../src/drivers/baro.c),
wiring in `controller_step` (main.c). The DPS310 (I2C2, 32 Hz, 8x oversampling) gives the height above the
pressure it read while disarmed (the reference follows the weather with a 5 s time constant until arming, then
freezes; readings below it count as 0). A three-state observer (height, climb rate, accelerometer bias; all poles at
1.8 rad/s) integrates the vertical acceleration (accelerometer through the attitude, 10 Hz low-pass, gravity removed)
and is pulled to the baro. In flight 28 single baro samples scattered by +-20-30 cm with the motors running (+-2.5 cm
on the bench), which is why it is blended and not used directly.

Hold (switch on CH7 above 1700 us, `ALT_SW_CH` in main.c; SwC/CH6 stays the calibration switch):
- It only engages above 0.80 m (baro unreliable near the ground: ground effect, spin-up pressure spikes) and gives
  up below 0.45 m; the target stays between 0.75 m and 6 m. After giving up, the switch has to go off before it engages again.
- At engage: target = height + 0.8 s of climb, and the stick position at that moment is the centre. The stick then
  commands a climb rate (dead band +-80 us, full rate at +-280 us: +1.0 m/s up, -0.8 m/s down); with it centred the
  height is held.
- Control: climb-rate target = stick rate + 1/s * height error (limited to 1.5 m/s); collective correction =
  60 us per m/s of rate error + an integrator (25 us per m/s*s, limit 80 us), total limited to +-150 us around the
  throttle the stick had at engage. The roll/pitch/yaw loops are untouched.
- Switch off, no baro sample for 300 ms or below 0.45 m: the stick takes over, plus the collective the hold had
  added, which runs out over 3 s (flight 29: handing back at once dropped the quad 1 m/s, because the stick sat
  about 30 us under the hover). Stick at the bottom or disarm: the stick at once. SwA up still stops the motors.
- Flight 29 (first test, 23 s in hold, 1.0-2.1 m): the height followed the baro smoothly, with none of the 60 cm
  swings of the manual flying; it approached the target slowly (the integrator needed ~10 s to find the +30 us the
  stick was short of) and the narrow +-40 us dead band let the target creep, so both were widened/sped up.
- PC simulation (noisy baro and accelerometer, 35 ms thrust lag, 20 us hover offset): about 15 cm rms hold error,
  integrator converges to the offset. Not flown yet.

The flight log gets `alt_cm`, `vz_cms`, `alt_tgt_cm`, `alt_dthr_us`, `alt_hold` (0 off, 1 holding, 2 handing back).
- A step in the baro reading of more than about 8 m while armed is refused and recorded
  ([flight_log.md](flight_log.md), "Barometer events"), so the hold lets go after 300 ms.

Console key `u` shows the baro, the fused height, climb rate and bias live.
