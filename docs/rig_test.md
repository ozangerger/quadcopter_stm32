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
- The rod may instead run **along an arm**: choose the "arm" axis (`x` twice).
  Only the two motors on the free arm then respond, and the integrator stays
  off. The props reach 35 cm along the rod that way, so keep the supports at
  least 45 cm from the centre.

## Safety

- Stand well back, behind a barrier or with eye protection. No people or pets.
- Never touch the quad while it is armed. **SwA up** stops it. Do not rely on
  switching the transmitter off: that takes about 3 s.
- Unplug the battery before going near the props.
- USB cable at least 2 m long, led out along the rod, clear of the props.
- Take the props off again before using `MOTORS!` or `ESCCAL!`.

The board disarms if the quad tilts past 45° for 0.1 s or rolls or pitches
faster than 250°/s. The output limits were 1400 µs average and
1500 µs per motor, which was not enough to lift it. They are now 1550 and 1650,
which probably is: only run the rig with the quad tied down.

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
| `x`            | next axis: roll, pitch, arm (disarmed)        |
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

Same day: at 1100 µs one motor started later than the others, so the lowest
running output was raised to 1150 µs.

**2026-12-12, strapped down, props on, up to full stick (1399 µs average).** All
four motors started together with the 1150 µs minimum. Vibration grows with
throttle: raw gyro std 3 °/s at 1175 µs, 8 °/s at 1275 µs, 17 °/s at 1400 µs
(peak 51 °/s); filtered std up to 6 °/s. Controller noise up to 32 µs, mostly
the D term, so raising rate D will need care. No cut-off triggered. The measured
roll went from 0.7° to 4° during the run and read 0.5° afterwards: not yet known
whether the quad shifted in its ties or the estimate drifted with vibration.

**2026-12-12, on a broomstick across two chairs, normal mode (not rig mode).**
The quad rolled a full turn. The tilt cut-off then needed 0.5 s past 70° and
had no rate limit; both are now tighter in every mode. Cause of the roll not yet
known.
