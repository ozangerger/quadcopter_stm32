# Stabilization plan

Written 2026-12-13. Goal: the quad holds its rotor plane level well enough that
hovering needs little stick work, and later drifts little on its own.

Altitude is handled separately ([control.md](control.md), "Altitude hold"; lidar
to follow).

## Where we are

The quad flies free and stable for 60–100 s, but drifts slowly and needs constant
roll and pitch correction. From flights 21, 22, 25 and 27–29:

| Quantity (roll and pitch)                     | Now          |
|-----------------------------------------------|--------------|
| Angle minus setpoint, whole flight            | 1.2–2.1° rms |
| Angle minus setpoint, sticks still            | 0.7–1.6° rms |
| Average stick offset                          | under 0.65°  |
| Accelerometer vibration (`acc_vib_mg`)        | ~1000 mg     |

How these are measured, so later flights compare like with like:

- Airborne part only: `thr_us` above 1420, minus the first 3 s and last 2 s.
- "Sticks still": 1.5 s windows in which the angle setpoint moves less than 0.8°.

What this says:

- The loop does not hold the angle it is asked for. A 1.5° tilt held for 2 s
  moves the quad about half a metre.
- A fixed level error is a small part of the problem.
- The errors are against the quad's own estimate. The true tilt error is unknown
  and may be larger.
- Even a perfectly level quad keeps any speed it already has. Stopping drift
  needs a sensor that sees horizontal motion.

## Phase 0: repeatable measurement

- Add `scripts/flight_metrics.py`: reads a flight CSV and prints the table above.
- Standard test flight: level calibration first (SwC down), then 60 s of hover at
  about 1 m or higher, in calm air, over the same spot, correcting only as needed.
- Fly it once with the current firmware as the baseline.

**Done when** the baseline is in [../logs/README.md](../logs/README.md).

## Phase 1: cheap fixes

1. **Keep the level trim.** It is held in RAM only, so every power-up and flash
   starts at 0.00/0.00. Store it in MCU flash, as
   [calibration.md](calibration.md) already describes. Until then, run the level
   calibration before each flight.
2. **Cut vibration.** Balance the props, check that all four are the same model,
   check the FC grommets and the motor mounts. Compare `acc_vib_mg` before and
   after. This also decides how much D the rate loop can take.
3. **Fix the docs.** [flight_log.md](flight_log.md) says the accelerometer time
   constant is about 1 s; in flight the gain is 0.1, about 10 s.

**Done when** the trim survives a power cycle and the test flight has been
repeated.

## Phase 2: tune the attitude loop

Current gains: angle P 3, rate P 0.035, rate I 0.04, rate D 0.

1. Fit a model from motor commands to body rates (gain, motor lag, delay) for roll
   and pitch, using `flight_23_ident_250hz.csv` and `flight_24_ident_250hz.csv`.
   Record it in [control.md](control.md) under "Motor lag".
2. Check the model: simulated with the current gains, it should reproduce the
   measured response and error. If it does not, record a new identification
   flight before going further.
3. Simulate changes to rate I, angle P, rate P and a small rate D. Keep only
   values that stay stable with the motor gain and delay each off by 30%.
4. Fly one change at a time, low over grass, using the standard test flight.
   Revert anything that oscillates or gets warm motors.

Optional: a disarmed-only console command to set gains in normal mode, so each
step does not need a flash.

**Target** (proposed, not yet shown to be reachable): sticks-still error of 0.7°
rms or less on both axes. The delay from command to torque, about 55 ms, limits
how stiff the loop can be.

**Delay predictor and LQR** (2026-12-14, offline only, nothing flown;
[`scripts/predictor_study.py`](../scripts/predictor_study.py)):

- A predictor in front of the existing P terms, with retuned gains, did better
  in simulation than LQR. It only helps with the retune.
- Flight 42 (hard pitch moves): the fitted delay is about 66 ms on pitch (52-85),
  against 48 ms in "Motor lag", and the pitch integrator came within 7 us of its
  50 us limit.
- Candidate to fly against today's set on a radio switch: angle P 3.23, rate P
  0.0508, I 0.0989, D 0.00043, stick feedforward 0.45, predictor 30 ms, I limit
  70 us.

## Phase 3: see the ground (optical flow + lidar)

This is what reduces drift.

1. Choose the sensor: a PMW3901 flow board next to the lidar already ordered, or a
   combined module such as the MicoAir MTF-01. Check the free UART or SPI pads and
   the I2C pads for the lidar.
2. Driver and logging only: flow, height, and the flow with body rotation
   removed. Check signs and scale by moving the quad by hand, then in flight.
3. Estimate horizontal velocity from flow, height, gyro and accelerometer.
4. **Velocity damping:** add a small angle setpoint that opposes the velocity
   (limited to about ±5°), on a radio switch. Sticks still command as now.
5. Later, if wanted: position hold.

Limits: flow needs light and a textured floor, and works only within the lidar's
range. With the sensor out of range or the data stale, the correction fades out
and the quad is in plain angle mode.

**Target** (proposed): sticks centred, under 0.5 m of drift in 10 s in calm air.

## Not planned for now

- **Drag-aided EKF** (tilt and velocity from the accelerometer's rotor drag
  signal). The signal is visible in flights 23 and 24 but weak: about 10 mg,
  explaining 13–21% of the slow accelerometer variation, from two 18 s records
  without ground truth. Flow measures velocity far better. Reconsider if flow
  cannot be used.
- **Fusing the two IMUs.** Both see the same frame vibration, so the gain is small.
  IMU2 stays as a check.

## Order and dependencies

Phase 0, then 1, then 2. The sensor for phase 3 can be ordered now, and its
driver work does not have to wait for phase 2; closing the velocity loop does.
SD card logging ([handoff.md](handoff.md)) helps with longer captures but blocks
nothing here.
