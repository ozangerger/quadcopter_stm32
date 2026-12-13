# Flight control design

Decisions for frame layout, mixing, estimation and the control loops. Hardware
and pins are in [hardware.md](hardware.md), calibration in
[calibration.md](calibration.md).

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

Output pads S1–S4 map to M1–M4 through a table in the firmware. It is filled in
from the USB motor test, so the ESC wiring does not have to change.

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
Each integrator also stays within its own limit, is off below 1390 µs and above 20° tilt, and
is zeroed on the ground.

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

### Limits and first gains

Units: rate-loop output is the per-motor command change in [−1, 1] (full range
= 1000 µs), rates in rad/s, angles in rad.

| Item                          | Start value                    |
|-------------------------------|--------------------------------|
| Max angle (angle mode)        | 30°                            |
| Max roll/pitch rate setpoint  | 150 °/s                        |
| Max yaw rate setpoint         | 90 °/s                         |
| Angle loop P                  | 3 (rad/s per rad)              |
| Roll/pitch rate P             | 0.01                           |
| Roll/pitch rate I             | 0.005                          |
| Roll/pitch rate D             | 0.0005                         |
| Yaw rate P                    | 0.1                            |
| Yaw rate I                    | 0.05                           |
| Yaw rate D                    | 0                              |
| Rate I limit                  | ±0.1                           |
| Yaw output limit              | ±0.2 (keeps yaw from starving roll/pitch) |

The roll/pitch P is about half of the model estimate (~0.02 for a ~10 rad/s
loop with this motor lag). Tuning on the rig raises P until it just starts to
oscillate, backs off, then adds D, then I.

Yaw needs a higher gain because yaw torque comes only from prop drag: about
3 rad/s² per 0.1 output, against ~55 rad/s² for roll.

## Control structure

```
sticks ─> angle loop ─> rate setpoint ─> rate PID ─> mixer ─> S1–S4
              ▲                             ▲
       attitude estimate              filtered gyro
```

### Rate loop (inner, 1 kHz)

- PID per axis on body rates.
- D computed on the measured gyro rate, not the error (no setpoint kick).
- I is clamped, and held at zero while throttle is low / not airborne.
- Output normalised to [−1, 1] before the mixer.

### Angle loop (outer, 1 kHz)

- P controller: angle error → rate setpoint, with a rate limit.
- Roll/pitch sticks set target angle, max 30° to start.
- Yaw stick always sets a yaw rate (no heading hold).

### Modes

- **Angle (self-level)**: first flights.
- **Acro (rate)**: later. Sticks set the rate loop setpoint directly.

### Throttle

From CH3 through a two-slope curve: armed idle (1150 µs) at the bottom of the
stick, 1460 µs at 55% of the travel, and 1590 µs at full stick (a reference at 11.1 V; the battery compensation scales it).
The upper slope (about 29 µs per 100 µs of stick) keeps hover corrections
small. Altitude hold (baro) is a later addition.

Battery compensation: the throttle above idle is multiplied by `(11.1 V / V)^1.6`
(limited to 0.75–1.25, voltage filtered over 2 s while armed), so the hover stays at the
same stick position as the pack sags and full stick gives the same thrust. Fitted from
flights 19 and 20: hover about 1450–1460 µs at 12.2–12.5 V and 1520–1540 µs at 11.0–11.1 V.
The log's `thr_us` is the compensated collective; the yaw bias is fitted on the
uncompensated one, so it follows the thrust, not the voltage.

## Attitude estimation

- Mahony complementary filter on a quaternion, 1 kHz.
- Gyro integrated after bias removal (see calibration.md).
- Accel corrects roll/pitch drift. The correction is ignored when
  |accel| is outside 1 g ± 0.15 g.
- No magnetometer: yaw drifts slowly, which is fine with rate-controlled yaw.
- Level trim from calibration is applied to the output angles.

## Timing

| Task                                    | Rate       |
|-----------------------------------------|------------|
| IMU read (timer-triggered SPI + DMA)    | 1 kHz      |
| Estimator, angle loop, rate PID, mixer  | 1 kHz      |
| Motor PWM update                        | 400 Hz     |
| iBUS frames                             | ~143 Hz    |
| Battery voltage                         | 50 Hz      |

## Filtering (starting values)

- Gyro: 2nd-order low-pass, ~50 Hz (was 80 Hz until flight 18). 10" props hover around 5–6k rpm, so the
  main vibration is near 90–100 Hz.
- D term: low-pass ~50 Hz.
- Notch filters only if logs show a clear vibration peak.
- Logs go to the microSD card for tuning.

## Safety

| Condition                                      | Action                         |
|------------------------------------------------|--------------------------------|
| Arm: SwA on + throttle low + calibrated + link OK + tilt < 25° + VBAT > 10.5 V | arm |
| SwA off                                        | disarm                         |
| Tilt > 70° for 0.5 s                           | disarm (crash)                 |
| No iBUS frame for 100 ms, on test rig          | motors to 1000 µs              |
| No iBUS frame for 100 ms, in flight            | level, slow descent, then disarm |
| VBAT < 3.5 V/cell (10.5 V)                     | warning (LED/buzzer)           |
| VBAT < 3.3 V/cell (9.9 V)                      | land                           |

### Implemented so far (bench stage, props off)

`src/arming.c` (arming and limits) and `src/controller.c` (stabiliser).

- SwA (CH5) up = disarmed. Moving it down arms, if the radio link is OK, the
  throttle is low, the gyro is calibrated, tilt is under 25° and no motor test
  or ESC calibration is running. After a refusal, a disarm or a link loss, SwA
  has to go up again first.
- Armed: stick at the bottom (≤ 1050) = motors stopped, whatever the controller
  asks. Above that the controller drives M1–M4 (= S1–S4): average 1150–1590 µs
  from the stick (reference at 11.1 V), each motor limited to 1150–1700 µs (limits raised
  from 1400/1500 on 2026-12-12 so the quad can lift, and from 1550/1650 after flight 25, when
  the hover reached the old ceiling and the quad could not climb).
- Tilt past 45° for 0.1 s disarms, as does rolling or pitching faster than
  250°/s, or 20 ms without gyro data. These are bench limits.
- A hardware watchdog (1 s) starts at the first arm and resets the board if the
  firmware freezes. `DFU!` then resets first, because only a reset stops it.
- SwA up or link loss disarms at once. If the main loop stalls for 100 ms the
  outputs drop to 1000 µs and the board disarms.
- Disarmed, the outputs send 1000 µs from boot so the ESCs can arm.
- Blue LED blinks fast while armed.
- Bench tested 2026-12-12, props off, all four motors: arm, throttle, disarm,
  refusal with high throttle and link-loss disarm. The receiver takes about 3 s
  to report a switched-off transmitter, so SwA is the way to stop.
- Controller-driven outputs checked 2026-12-12, battery out: motor commands,
  stick-low override, tilt disarm (0.5 s past 70°) and `DFU!` flashing with the
  watchdog running.
- Same day, battery in, props off: all four motors run from the controller.
- Battery (`src/battery.c`, sense on PC0): no arming below 10.5 V. Below 10.5 V
  for 2 s the red LED blinks slowly, below 9.9 V quickly; the warning stays
  until disarmed. It never disarms or cuts throttle. With no battery reading,
  arming is allowed only with a USB console (bench). `ESCCAL!` is refused while
  a battery is detected. Console key `v` shows the voltage. Calibrated and
  checked 2026-12-12: matches a multimeter at 11.9 V, reads 0 V unplugged.
- Rig mode (`RIG!`, [rig_test.md](rig_test.md)): one axis driven, integrator
  on, gains adjustable, run log, tighter tilt and rate cut-offs.
- Not yet: rate integrator in flight (off until airborne can be detected), a
  buzzer.

Console key `m` shows each motor's difference from the average, armed or not.
With the first gains the corrections are small (about 10 µs for a 20° tilt),
so expect to raise them on the rig.

Preview check 2026-12-12, battery out: tilt right and nose down, roll, pitch and
yaw sticks, and turning the frame by hand all raised the expected motors
(bring-up step 2 passed). With the throttle at zero the mixer still lifts the
average to make room for a correction (about 1260 µs at full yaw stick), which is
why stick at the bottom overrides the controller.

## Bring-up order

1. Props off, USB motor test: spin each output alone, record position and
   direction, fill the S→M table. Reverse a motor by swapping two motor wires.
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

## Altitude hold (barometer + accelerometer)

Code: [src/estimation/alt_hold.c](../src/estimation/alt_hold.c), driver [src/drivers/baro.c](../src/drivers/baro.c),
wiring in `controller_step` (main.c). The DPS310 (I2C2, 32 Hz, 8x oversampling) gives the height above the
pressure it read while disarmed (the reference follows the weather with a 5 s time constant until arming, then
freezes; readings below it count as 0). A three-state observer (height, climb rate, accelerometer bias; all poles at
1.8 rad/s) integrates the vertical acceleration (accelerometer through the attitude, 10 Hz low-pass, gravity removed)
and is pulled to the baro. In flight 28 single baro samples scattered by +-20-30 cm with the motors running (+-2.5 cm
on the bench), which is why it is blended and not used directly.

Hold (switch on CH7 above 1700 us, `ALT_SW_CH` in main.c; SwC/CH6 stays the calibration switch):
- It only engages above 0.80 m (baro unreliable near the ground: ground effect, spin-up pressure spikes) and gives
  up below 0.45 m; the target never goes below 0.75 m. After giving up, the switch has to go off before it engages again.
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
Console key `u` shows the baro, the fused height, climb rate and bias live.
