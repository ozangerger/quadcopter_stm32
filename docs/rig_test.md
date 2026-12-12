# Single-axis rig: first run with props

Tunes roll (then pitch) with the quad held so it can only rock about one axis.

## The rig

```
   support            quad, fixed to the rod            support
     ||                        ||                          ||
  ===||========================##==========================||===  rod, front-to-back
     ||                                                    ||
  ───┴┴────────────────────────────────────────────────────┴┴───  heavy table
```

- Rod along the front-to-back line, between the two front and two rear arms.
- Fix the quad to the rod so it cannot twist or slide on it. The rod turns
  freely in the supports, and cannot slide or jump out of them.
- Rod as close to the height of the centre of gravity as you can get it.
- Supports at least 35 cm from the centre of the quad (the props reach about
  29 cm), and the rod at least 40 cm above the table or floor.
- Supports clamped or weighted down.
- For pitch, turn the quad on the rod so the rod runs left-to-right.

## Safety

- Stand well back, behind a barrier or with eye protection. No people or pets.
- Never touch the quad while it is armed. **SwA up** stops it. Do not rely on
  switching the transmitter off: that takes about 3 s.
- Unplug the battery before going near the props.
- USB cable at least 2 m long, led out along the rod, clear of the props.
- Take the props off again before using `MOTORS!` or `ESCCAL!`.

In rig mode the board also disarms if the quad tilts past 45° for 0.2 s or
rotates faster than 250°/s. The output limits stay at 1400 µs average and
1500 µs per motor, which should not be enough to lift it (estimate).

## Checks before fitting props

Battery in, props off, transmitter on:

1. Type `RIG!`. It prints the axis (roll) and the gains.
2. Type `c` to see the motor commands, then arm and raise the throttle a little.
3. Tip the right side down: M1 and M2 rise, together. M3 and M4 fall, together.
4. Yaw stick and nose up/down: no difference between the motors.
5. SwA up.

## Props

CCW props on M1 (front-right) and M3 (rear-left), CW props on M2 (rear-right)
and M4 (front-left), with the printed side up. Tighten them firmly. A wrong prop
pushes that corner down and the quad flips on the rod.

## Keys in rig mode

| Key            | Action                                        |
|----------------|-----------------------------------------------|
| `1` `2` `3` `4`| select rate P, rate I, rate D, angle P        |
| `+` `-`        | change the selected gain by 1.5× (disarmed)   |
| `x`            | switch between roll and pitch (disarmed)      |
| `s`            | show the gains                                |
| `l`            | print the log of the last run (disarmed)      |
| `q`            | leave rig mode                                |

Gains are lost at power-off or reset: write down the good ones.

The log holds the last 15 s with the throttle up, at 200 Hz: angle wanted and
measured (deg), rate wanted, filtered and raw (deg/s), controller output and
integrator (µs per motor) and average throttle (µs).

## Tuning order

Each run: arm, raise the throttle slowly to the same point every time, move the
right stick a few times with short flicks, lower the throttle, SwA up, print the
log, then change one gain by one step.

1. **Rate P** (`1`). Raise until it starts to shake quickly, then go down one
   step. With the first value it will barely react; that is expected.
2. **Rate D** (`3`). Raise while it reduces overshoot. Stop if the motors sound
   rough or get warm.
3. **Rate I** (`2`). Raise until it settles at the angle asked for.
4. **Angle P** (`4`). Raise until it returns to level briskly without bouncing.

The integrator runs only in rig mode, above 1200 µs average. Gains found at
this low throttle will act stronger near hover, so expect to lower them and
check again when the limits are raised.

## Results

**2026-12-12, strapped down (not on the rod), props on.** Throttle 1100–1208 µs
average, about a third of the stick. Gyro, raw: std 4–5 °/s, peak 14 °/s;
filtered: std 2–3 °/s, peak 8 °/s. Controller corrections up to 18 µs. No tilt
or rate cut-off. Vibration looks low at this throttle; not yet checked above it,
and the log samples the raw gyro at only 200 Hz.
