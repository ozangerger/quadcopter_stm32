# Link loss: plan for discussion

Status: **partly decided** in [design_plan.md](design_plan.md), which says what
is still open. A draft implementation exists (`src/failsafe.c` with a
host test), not committed, not flashed, not flown.

## Today

A lost link (no iBUS frame for 100 ms, or throttle below 950 us from the
receiver failsafe) stops the motors at once. In the air, the drone falls.

What is known:

- The transmitter has switched off by itself at least once (reported
  2026-12-14, cause unknown). Flight 52 ended with "radio link lost" 2 s after
  landing.
- When the transmitter is switched off, the receiver repeats the last stick
  positions before its failsafe: up to about 3 s ([hardware.md](hardware.md)).
  The firmware cannot tell during that time.

## Proposal (what the draft does)

| Situation | Action |
|---|---|
| Stick collective above 1420 us, motors running | level, hold heading, come down at 0.5 m/s |
| Below that, or on the rig | stop at once, as today |
| Sinking slower than 0.15 m/s for 1 s (landed) | ramp down at 100 us/s, disarm at 1350 us |
| Still in the air during that ramp | carry on descending |
| 30 s after the loss | ramp down whatever the estimate says |
| No barometer | 30 us under hover for 8 s, then ramp down |
| Link back: SwA down, stick above 1420 us for 0.2 s | pilot flies |
| SwA down, then up | stop. SwA already up (restarted transmitter) does not |

The climb rate is the altitude hold's estimate; the descent starts from the
hover collective the pilot has been using.

## Simulated, not flown

Real failsafe and estimator code over a vertical model, barometer noise and
disturbances from flights, 54 runs per case:

| Case | Motors cut in the air | Touchdown, typical / worst |
|---|---|---|
| As modelled | 0 | 0.57 / 0.79 m/s |
| Thrust per us 30 % lower or higher | 0 | 0.58 / 0.86 m/s |
| Barometer lost | 0 | 1.35 / 2.24 m/s |

Motors stop about 3 s after touchdown (up to 5 s; 8 s without the barometer).
Not modelled: tilt, drift, ground effect, a landing on uneven ground.

## To decide

1. **Kill switch.** With a descent, switching the transmitter off no longer
   stops the motors. The only ways left are tilting it past 45 deg, pulling the
   battery, or getting the link back and moving SwA. Acceptable?
2. **When to descend.** Only the stick decides. A link lost while the throttle
   is low in the air still stops the motors. Add the height as a condition?
3. **Link back.** Hand back as proposed, or never, and always land?
4. **Descent rate and time limit.** 0.5 m/s and 30 s are choices, not
   measurements.
5. **No barometer.** A hard landing (up to 2.2 m/s), or stop at once?
6. **Drift.** There is no position hold. Fly this only tethered or with space
   around?
7. **The 3 s of repeated sticks.** Measure it first. Can the receiver be set to
   react sooner?

## Order of testing, once agreed

1. Find out why the transmitter switches off.
2. Bench, drone battery unplugged: arm, stick near hover, transmitter off.
   Expect the descent message within about 3 s and a disarm about 5 s later.
3. Props off with the battery: the same, listening to the motors.
4. Low and tethered: switch off at under 1 m.
