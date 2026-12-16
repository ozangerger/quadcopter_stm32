# A quadcopter with its own flight software

I developed this drone's flight software from scratch with an AI pair, **without ArduPilot or PX4**. I started the
build on 11 December 2026, straight after wrapping up an RC-car robotics project, and by 15 December it was
hovering indoors.

![Flight 56: the drone hovering in a living room, filmed by two cameras, with the on-board log alongside](docs/media/hover.gif)

*A hover indoors, filmed by two cameras. The plots under the video are the drone's own records of the same flight.*

**At a glance:** own firmware in C on an STM32H743 · hover within 1.5–2° of the pilot's command · longest flight
113 s · 57 logged runs · ArduCopter flown on the same drone for comparison.

## What this shows

- **Hardware, hands-on:** I selected every part, some reused from my 2016 project, then assembled and verified the
  drone on the bench myself in about half a day.
- **Embedded and control engineering:** about 5,000 lines of C with no operating system and no flight library,
  from sensor and radio drivers to the control loops. I modelled and tuned the loops, and their stability margins
  are calculated and checked against the code.
- **Measured, not guessed:** every claim here comes with a log, a model or a test, and I wrote the weak spots down.
- **Fast, safe iteration with AI:** I decided the features, architecture and coding style, and co-authored and
  reviewed the code with Claude Code, which also helped with system design, flashing, reading logs and comparing
  results. I decide, fly and approve every flash. The loop: one change per test flight, the log read before any
  code changes, propellers off on the bench, a transmitter kill switch, PC tests for the safety logic. Along the
  way I sharpened reusable AI skills for control engineering, system engineering, coding guidelines and best
  practices. That is how 57 logged runs fit into five days, with one crash (flight 48, below).

## Features

- **Self-levelling:** the stick sets a tilt angle (up to 30°), held 1,000 times a second.
- **Heading hold** from the turn-rate sensor alone, with no compass.
- **Height help:** cancels climbs and sinks the pilot did not ask for.
- **Two motion sensors with automatic fallback**, and vibration filters that follow the motor speed.
- **Battery-aware thrust**, so the hover throttle does not creep up as the battery drains.
- **Safety cut-offs** on a tilt beyond 45°, a fast spin, a lost radio link, a lost sensor or a stalled motor, plus
  a transmitter switch that stops the motors at once.
- **Flight recorder:** every flight logged to an SD card 250 times a second, nothing dropped.

Built but switched off until tested properly: automatic **altitude hold** and a **delay predictor**.

## Performance

| Measure | Result | Note |
|---|---|---|
| Control loop speed | 1,000 updates per second | |
| Following the pilot in a hover | roll 1.8°, pitch 1.5° average error | flight 56, 50 s in the air |
| Heading, hand off the stick | drifted 2.2° in 50 seconds | no compass |
| Height with the help on, stick still | inside a 31 cm band for 16 s | without it, 5 s stretches typically spanned 55 cm |
| Stability margin (model) | 43° roll and pitch, 69° heading | rule of thumb: at least 30° |
| Longest flight | 113 seconds | flight 41 |
| Longest altitude hold | 42 seconds, 12 cm average error | flight 40, before it was switched off |
| Tests that run without the drone | 7 suites, all passing | |

**Against a mature product:** I also flew the same drone with ArduCopter, the best-known open-source flight
software. At its first tuning it held the drone about twice as steady as my firmware does. Closing that gap is
part of the next steps; the comparison is in the extended version.

![How long each flight lasted, flights 12 to 57, with the capability added at each step](docs/media/progress.svg)

*Each bar is one flight. Notes mark where a new capability first flew. The red bar is flight 48.*

## Flight videos

Two cameras and the on-board log side by side. Click a thumbnail to watch on YouTube.

[![Flight 55: a longer hover indoors](https://img.youtube.com/vi/xWeWhQmJx9o/hqdefault.jpg)](https://youtu.be/xWeWhQmJx9o)

*Flight 55: a longer hover indoors, 62 s in the air.*

[![Flight 56: a hover indoors](https://img.youtube.com/vi/4OVRcp2Ci2U/hqdefault.jpg)](https://youtu.be/4OVRcp2Ci2U)

*Flight 56: a hover indoors, the flight in the animation above.*

[![Flight 57: a hover with yaw turns](https://img.youtube.com/vi/IjJLx470O3U/hqdefault.jpg)](https://youtu.be/IjJLx470O3U)

*Flight 57: a hover with yaw turns.*

## What went wrong

- **I connected the motor wires in mirrored order.** The drone corrected the wrong way. The logs showed it, I
  swapped the wires and threw out the conclusions from the first flights.
- **A motor controller burnt out mid-flight** (flight 48), mainly because of a faulty solder joint on a thin wire.
  I replaced it, and the new feature running at the time stays off until I have tested it properly.
- **A sensor gave wildly wrong heights** in two flights. The cause is unknown, so the software now refuses
  readings that jump too far and records what the sensor sent.

## Next steps

Today I fly it by hand in a stable hover, a few metres up, with no position hold and no automatic landing. My goal
is to fly in a cleared room, holding **within 0.5 m sideways and 10 cm in height for 30 seconds, hands off**, one
change per test flight:

1. **Safety first:** arming tests, a 30° total tilt limit, a spin cut-off that one bad reading cannot trip, and an
   automatic descent on a lost radio link.
2. **Re-prove what is switched off:** altitude hold and the delay predictor, with extensive tests.
3. **Add a position sensor** (optical flow with a range finder), then hold position.
4. **Then indoors:** propeller guards, a cleared room, and five good outdoor flights first.

Later: DShot ESCs with motor feedback and a longer flight time, ROS 2 telemetry and a ground station, comparisons
with PX4 and INAV, GPS odometry, and mission planning and execution. The full ordered list is in the
[extended version](README_EXTENDED.md#what-is-next); the agreed plan is in [`docs/design_plan.md`](docs/design_plan.md).
Nothing here is built yet.

## Bill of materials

| Qty | Part | Notes |
|---|---|---|
| 1 | Matek H743-SLIM flight controller | STM32H743, two onboard IMUs (motion sensors), barometer and battery voltage sensor |
| 4 | 2212 1000 kV brushless motor (2212T) | |
| 4 | SimonK 30 A ESC (motor controller) | plain PWM signal, no DShot |
| 4 | 1045 propeller (10 × 4.5 in) | 2 clockwise and 2 counter-clockwise |
| 1 | F450 frame | 450 mm diagonal |
| 1 | Matek PDB-XT60 power distribution board | 5 V and 12 V regulated outputs |
| 1 | 3S LiPo battery, 11.1 V, 5500 mAh | |
| 1 | FlySky FS-i6X transmitter and FS-iA10B receiver | iBUS link |
| 1 | microSD card, 32 GB | flight recorder |

Wiring, the pin map of every connection and the measured details of each part are in
[`docs/hardware.md`](docs/hardware.md).

## Go deeper

- **[README_EXTENDED.md](README_EXTENDED.md):** the full version for engineers, with the control models, margins,
  identification work, tools and the ArduCopter comparison.
- **[Roll and pitch loop](docs/loops/roll_pitch.md)** and **[yaw loop](docs/loops/yaw.md):** the control design,
  generated from the source so it cannot drift from the code.
- **[Flight log table](logs/README.md):** one row per flight, with what was changed and tested.

Licensed under the [MIT licence](LICENSE). Third-party code (CMSIS, FatFs, TinyUSB) is fetched by
`scripts/fetch_deps.sh` under its own licences and is not part of this repository.
