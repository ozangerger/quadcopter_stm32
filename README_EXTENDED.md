# Quadcopter flight software from scratch (STM32H743)

> Extended version, for engineers: loop models, margins, identification, tooling and the comparison in detail.
> The short version is [README.md](README.md).

A quadcopter that flies on firmware developed for this project, **not ArduPilot or PX4**: bare-metal C on an
STM32H743, from the clock tree and SPI drivers to the attitude loops, the logging and the failsafes. I decided the
features, the architecture and the coding style, and co-authored and reviewed the code with Claude Code. I also
flew the same board and airframe with ArduCopter 4.7.3 for comparison ([below](#comparison-with-arducopter)). It
hovers in angle mode (my first tests were low and tethered), and every claim below comes with the log, the model
or the test that backs it.

![Flight 56: free hover indoors, two cameras beside the onboard log](docs/media/hover.gif)

*Flight 56, a free hover indoors in angle mode, filmed by two cameras. The plots are
drawn from the board's own log (250 Hz): position, height, heading, and roll and pitch command against actual.
Position and height are estimated from the log; the green curves are measured from the two cameras, and appear
only where both see the drone, below about 1.2 m. Footage and log are lined up by `scripts/log2video.py`.*

## Results

| What | Result | Evidence |
|---|---|---|
| Hover in angle mode, no position sensor | 57 logged runs (flights and bench runs) between the first commit on 12 Dec 2026 and flight 57 on 15 Dec; flights up to about 100 s | [`logs/README.md`](logs/README.md), one row per flight |
| Attitude tracking in a hover | roll 1.8° and pitch 1.5° rms from the stick command (flight 56, 50 s in the air) | [figure below](#flight-results) |
| Heading hold, no compass | yaw stick untouched for 50 s: heading −2.2° at the end, between −2.8° and +5.6° on the way | same flight |
| Height help | stick still for 16 s: height stayed within 1.56–1.87 m (without it, 5 s stretches with a still stick typically spanned 0.55 m) | flight 54, [`docs/control.md`](docs/control.md) |
| Roll/pitch loop margins (model) | phase margin 43°, gain margin 9.1 dB, crossover 1.75 Hz | [`docs/loops/roll_pitch.md`](docs/loops/roll_pitch.md) |
| Yaw loop margins (model) | phase margin 69°, gain margin 10.9 dB, crossover 1.31 Hz | [`docs/loops/yaw.md`](docs/loops/yaw.md) |
| Test coverage | 7 host-side test programs (PC, no hardware), all pass; both loop pages checked against the source | `tests/*/run.sh`, `scripts/loop_*.py --check` |

## Progress

The build started on 11 December 2026, right after the RC-car project; I selected the parts myself (some reused from my
2016 project), and assembled and verified them myself in about half a day. First commit on 12 December 2026, first altitude hold on 13 December (flight 29), flight 57 on 15 December. Each bar
is one flight, in the order flown; the notes mark where a capability first flew.

![Time in the air per flight, flights 12 to 57](docs/media/progress.svg)

| Milestone | Best so far |
|---|---|
| Longest flight | 113 s in the air (flight 41) |
| Longest altitude hold | 42 s, 12 cm rms from the target (flight 40) |
| Flights in the log | [every one](logs/README.md), with what was changed and tested |

### Built up one problem at a time

In the order the blocks were added. "Flight" is where each one first flew.

| # | Added | Problem it solves | Flight |
|---|---|---|---|
| 1 | Rate PID, angle loop, X mixer | Self-levelling | 1 |
| 2 | Integrators | Steady lean: the centre of gravity is off-centre | 6 |
| 3 | Accelerometer low-pass | Vibration left the attitude estimate running almost on gyro alone | 10 |
| 4 | Motor-tracking gyro notches, less accelerometer trust in flight | Vibration moves with throttle; in a hover the accelerometer cannot see tilt | 11 |
| 5 | Stick feedforward | Sluggish stick response | 14 |
| 6 | Two-slope throttle curve | Height too sensitive to the throttle stick | 17 |
| 7 | Yaw bias | Counter-clockwise motors must run faster, more so at high thrust | 19 |
| 8 | Cap-aware mixer, yaw thrust compensation | A motor at its limit lost roll and pitch authority | 20 |
| 9 | Battery compensation | Hover throttle crept up as the battery sagged | 21 |
| 10 | Yaw limit near the motor cap | A yaw turn pushed motors into the cap and cost thrust | 22 |
| 11 | Tilt compensation | A tilted quad loses lift | 23 |
| 12 | Anti-windup | Integrators wound up while outputs were saturated | 27 |
| 13 | Altitude hold (barometer + accelerometer) | Holding height by hand took constant throttle work; disabled since flight 48 | 29 |
| 14 | Rate D term, fixed 62 Hz notch | More damping, without amplifying a resonance that ignores throttle | 33–34 |
| 15 | Notches driven by uncompensated throttle | Battery compensation misplaced them on a drained pack | 36 |
| 16 | Heading hold | Yaw only controlled turn rate, so the heading wandered | 37 |
| 17 | Barometer step guard | The height reading jumped by 82 m and 66 m | 41 |
| 18 | Both IMUs averaged, with fallback | No backup if the flying IMU failed | 42 |
| 19 | Delay predictor | The 48 ms motor delay limits the loop gains. Disabled since flight 48 until it has been validated with extensive tests | 44 |
| 20 | Height help with climb-rate damping | Holding height by hand still took constant throttle work | 54 |

## The system

The full parts list is the [bill of materials](README.md#bill-of-materials) of the short README.

| | |
|---|---|
| Flight controller | Matek H743-SLIM V3, STM32H743 (480 MHz), two ICM-42688 IMUs on SPI, DPS310 barometer on I2C |
| Airframe | F450, 4 × 1000 kV motors, 10" props, 3S 5500 mAh, SimonK ESCs on 400 Hz PWM |
| Radio | FlySky iBUS receiver, link-loss detection in firmware |
| Firmware | about 5,000 lines of C on CMSIS registers (no HAL, no RTOS, no flight stack), TinyUSB for the console, FatFs for the SD card, built with CMake and `arm-none-eabi-gcc` |
| Tools | Python scripts for logs, replay, diagrams, loop analysis and identification |

What the firmware does today:

- **1 kHz control loop** with cascaded angle and rate PID on roll and pitch, heading hold on yaw, a mixer that
  keeps attitude authority over thrust, battery-voltage compensation, tilt and yaw-thrust compensation, and
  conditional-integration anti-windup.
- **Estimation:** two IMUs averaged with fallback if one fails, a Mahony attitude filter, throttle-tracking
  notch filters on the gyro, and a three-state barometer and accelerometer observer for height.
- **Height help:** cancels the vertical acceleration the throttle did not ask for and damps the climb rate.
- **Protection:** disarm on tilt above 45°, rotation above 250 °/s, gyro loss, motor stall or link loss; a
  guard that refuses barometer steps; a switch that stops the motors at once.
- **Logging:** every arming writes a 250 Hz log to the SD card (all sticks, switches, gains and both IMUs at
  1 kHz), with no dropped records and no missed control ticks measured on the bench and in flight.

## Control architecture

The whole controller, drawn from the source by [`scripts/gen_system_diagram.py`](scripts/gen_system_diagram.py)
so that every number on it is the number in the code:

![controller block diagram](docs/system_loop.svg)

Detail views: [roll and pitch](docs/attitude_loops.svg), [yaw heading hold](docs/heading_hold.svg),
[height help](docs/height_help.svg).

### Roll and pitch

An angle loop (P with stick feedforward) around a rate loop (PI, with D on the measurement), both at 1 kHz. The
plant is identified as `K e^(−sT) / s`, with K = 0.27 rad/s² per µs of motor differential and T = 48 ms for
motor lag and dead time together. The page [`docs/loops/roll_pitch.md`](docs/loops/roll_pitch.md) follows the
layout of Ogata's *Modern Control Engineering*: block diagram, symbols tied to source names, plant, controller,
specifications against achieved values, Bode plot, step response.

![roll and pitch loop, block diagram](docs/loops/roll_pitch_blocks.svg)

Open loop, with the phase and gain margins marked (dashed: gain and delay each off by 30 %), and the inner rate
loop on its own:

![roll and pitch open-loop Bode plot](docs/loops/roll_pitch_bode.svg)

![roll and pitch inner rate loop Bode plot](docs/loops/roll_pitch_bode_rate.svg)

| Model | Nominal | Gain and delay each off by 30 % |
|---|---|---|
| Phase margin | 43° | 28° |
| Gain margin, upward | 9.1 dB | 4.6 dB |
| Peak sensitivity Ms | 1.69 | 2.89 |
| 10° step, rise time 10–90 % | 0.22 s | |
| 10° step, overshoot, settling (2 %) | none, 0.85 s | |

![roll and pitch 10° step response](docs/loops/roll_pitch_step.svg)

The worst corner is below the rule-of-thumb target of 6 dB for the gain margin. The page says so, and it lists
which targets are proposals rather than agreed requirements.

### Yaw

The same cascade with a heading reference model, no D term and a plant with damping (propeller drag). Phase margin
69° nominal and 51° worst, gain margin 10.9 dB and 6.6 dB.
[`docs/loops/yaw.md`](docs/loops/yaw.md) also documents the known weakness: with no magnetometer the heading is
the integral of the gyro, so it drifts (1.5° in 90 s on the bench).

![yaw loop, block diagram](docs/loops/yaw_blocks.svg)

![yaw open-loop Bode plot](docs/loops/yaw_bode.svg)

![yaw step response](docs/loops/yaw_step.svg)

### Documentation that cannot drift from the code

The tables and figures of the two loop pages are written by
[`scripts/loop_roll_pitch.py`](scripts/loop_roll_pitch.py) and [`scripts/loop_yaw.py`](scripts/loop_yaw.py).
Each has a `--check` mode that fails when a gain, a limit or a log value no longer matches the page:

```sh
python3 scripts/loop_roll_pitch.py --check   # docs/loops/roll_pitch.md matches the source
python3 scripts/loop_yaw.py --check          # docs/loops/yaw.md matches the source
```

## Flight results

Flight 56, free hover indoors in angle mode, height 0.3–2.0 m, pilot on the sticks, no position sensor. The blue curve is
the measured angle and the red one is what the stick asked for.

![flight 56 attitude, heading and height](docs/media/flight_56_hover.svg)

Height help, flight 54. With the stick still, the height stayed inside a 31 cm band for 16 s. The first version
(acceleration only, flights 52 and 53) gave no help the pilot could feel, because a steady climb has no
acceleration to cancel. Adding climb-rate damping fixed that, after a simulation that turned out to be too
optimistic about the old version: the flight is the evidence, not the simulation.

![flight 54 height help](docs/media/flight_54_height_help.svg)

## System identification

The loop pages say how well each model parameter is known, and the audit
[`docs/identification/roll_pitch_audit.md`](docs/identification/roll_pitch_audit.md) goes through them:

- **Roll:** gain and delay were fitted on stick-driven response only, because a plain fit of rate on motor
  command is biased by the loop feeding gyro noise back. The fit explains 98 % of the stick-driven rate. An
  instrumental-variable fit over 20 later flights puts the delay at 56 ms (model: 48 ms) and K 9 % higher.
- **Pitch:** the fit is weak, because the sticks excite pitch half as much as roll. The roll values are
  used and marked **assumed**.
- **Not identified:** the split of the 48 ms into lag and pure delay, how K moves with throttle and battery,
  and the disturbance spectra. The sensitivity table shows the delay matters most (phase margin 58° at 24 ms,
  12° at 96 ms), so a [frequency-sweep experiment](docs/identification/roll_pitch_experiment_plan.md) is
  planned before any retune.

## Engineering tools

- **Replay:** `scripts/log2plot.py` (PlotJuggler tabs, including the rebuilt P, I, D and feedforward terms of
  every loop), `scripts/log2rerun.py` (3D replay in Rerun) and `scripts/log2video.py` (footage beside the log).
- **Two-camera check of the path:** the logs hold no position, so `scripts/log2video.py` estimates the path from
  tilt. `scripts/triangulate.py` checks it against two cameras: 0.27–0.29 m rms error in flights 55 to 57.
- **Host tests:** the SD logger and FatFs against a disk image, the dual-IMU fusion (175 checks), the
  barometer guard, the height help, the yaw hold, the delay predictor and the failsafe all run on a PC.
- **Simulation before flight:** `scripts/tune_attitude.py` runs the real controller around the identified
  model against flown logs (the controller's motor command correlates 0.92–0.99 with the flown one).

## Comparison with ArduCopter

To see what the same hardware does with a mature flight stack, I flashed the board with ArduCopter 4.7.3 on
15 December 2026 over DFU, with no change to the wiring: every pin used here has an ArduPilot function, and only
the motor order, the pitch stick direction and the board orientation needed settings. The parameters are in
[`ardupilot/matekh743_quad.parm`](ardupilot/matekh743_quad.parm). Before flying it, I ran props-off bench checks
of the attitude display, radio calibration, motor order and direction, the accelerometer calibration and the
radio failsafe. It then flew in Stabilize on the same 10" props, with initial tuning and a harmonic notch.

| Hover in a steady stretch | This firmware | ArduCopter 4.7.3 (Stabilize) |
|---|---|---|
| Roll attitude error | 1.7° | 0.9–1.0° |
| Pitch attitude error | 1.4–1.7° | 0.7–0.9° |

ArduCopter was steadier in these logs, by about a factor of two, and it was tuned with the harmonic notch and
filters on. The metrics may not be computed the same way (the ArduCopter figures are standard deviations of the roll and
pitch error; the other column is as quoted in the doc), and the numbers are taken from [`docs/arducopter_port.md`](docs/arducopter_port.md), which lists each
log and what was changed between them. Two further findings from the same flights: the harmonic notch halved the
D-term noise, and the raw vibration at the IMU stayed marginal (up to about 19 m/s²), which points at the props
or the front-left motor, not the firmware. The ArduPilot logs are not in this repository.

The same four panels as the flight 56 figure above, from the ArduCopter dataflash logs. Log 6 is the last one
with the harmonic notch on; log 5 is the second flight of its session, the steadiest in the doc. Heights come
from the barometer, which reads noisily near the ground in prop wash.
The heading panel also shows the yaw stick (green, in % of full stick). In the ArduCopter plots the red heading
is what it wants, which follows the stick: the short stick tap in log 6 is the 8° step.

![ArduCopter log 6: roll, pitch, heading and height](docs/media/arducopter_log6_hover.svg)

![ArduCopter log 5, second flight: roll, pitch, heading and height](docs/media/arducopter_log5_hover.svg)

ArduCopter logged attitude at 8–10 Hz in these flights, against 250 Hz for this firmware, so its curves are
smoother and hide fast wobbles; the errors above are over the whole airborne stretch, so they are not
directly comparable with the table.

## What went wrong, and what it taught

- **Mirrored motor wiring** (flights 1–2): roll and yaw were positive feedback, so the first conclusions about
  gains were void. I found it in the logs and fixed it by swapping signal leads; the log notes carry a warning on
  every affected flight.
- **A 40 Hz pitch vibration** amplified by the D term. D was switched off, then came back at 0.0005 behind
  throttle-tracking notch filters, with the noise above 20 Hz on the motor commands measured at each step.
- **Barometer steps of 66–82 m** in two flights, cause unknown. A guard now refuses steps over 100 Pa and logs
  the raw registers around each one.
- **A burnt rear-left ESC** in flight 48, while a delay predictor was running. The cause is mainly a faulty
  solder joint on a thin wire (the solder at the motor plug was gone). I replaced the ESC and the quad flew
  again. The predictor and altitude hold nonetheless stay disabled until further validation with extensive
  tests. The predictor had cut simulated pitch error by 27 %.

## What is next

Goal: hold position and height well enough to fly a cleared room, **within 0.5 m sideways and 10 cm in height for
30 seconds, hands off**, one change per test flight, in this order:

1. **Safety first:** arming tests, a 30° total tilt limit, a spin cut-off that one bad reading cannot trip, and an
   automatic descent when the radio link is lost.
2. **Re-prove what is switched off:** altitude hold and the delay predictor, with extensive tests.
3. **Close the gap to ArduCopter, and compare with PX4 and INAV:** measure the motor delay with a frequency sweep,
   then retune (the experiment is planned in
   [`docs/identification/`](docs/identification/roll_pitch_experiment_plan.md)). Then repeat the ArduCopter
   comparison with PX4 and INAV on the same drone where they support the board.
4. **Add a position sensor** (optical flow with a range finder): log it first, then use it for height, then for
   sideways hold.
5. **Better motor hardware:** ESCs with DShot, a digital command protocol that replaces the plain PWM signal of
   today's SimonK ESCs and gives feedback from the motors, plus a longer maximum flight time (the longest flight so
   far is 113 seconds, in short test flights).
6. **ROS 2 integration and a ground station:** telemetry, better visualisation, a ground station connected through
   ROS 2, and compatibility with other robotic systems.
7. **One automatic-mode switch**, with automatic descents on low battery and on a lost link, and the battery
   voltage sent to the transmitter.
8. **Then indoors:** propeller guards, a cleared room, a lit and textured floor, and five good outdoor flights in a
   row first.
9. **Odometry and GPS:** position and speed from the new sensors, and a GPS receiver for outdoor flight.
10. **Mission planning and execution:** plan a route in the ground station and have the drone fly it by itself,
    once the odometry is trustworthy.

Status: planned, none of it built yet. Steps 1, 2, 4, 7 and 8 are in my agreed plan
([`docs/design_plan.md`](docs/design_plan.md)); 3, 5, 6, 9 and 10 are proposals so far. The ArduCopter comparison
goes on with tuning and AutoTune ([`docs/arducopter_port.md`](docs/arducopter_port.md)).

## Limits, stated plainly

- Hand-flown, line of sight, a few metres up at most; only the first tests were tethered. There is no position hold, no autonomous mode and no
  link-loss descent in the flying build.
- No magnetometer: the heading drifts slowly.
- The margins are for a linear model with gain and delay assumed within ±30 %. The model is fitted on a narrow
  range of throttle (1445–1544 µs) and battery (11.4–12.2 V).
- A firmware crash or a watchdog reset in flight means a fall.

## Repository

| Path | Content |
|---|---|
| `src/` | firmware: `controller.c`, `main.c`, `estimation/`, `drivers/`, `storage/` |
| `docs/` | design notes, hardware, calibration, flight log format, loop pages, identification |
| `docs/loops/` | roll/pitch and yaw loop pages with Bode plots and step responses |
| `logs/` | flight CSVs, one per arming, with a README per flight |
| `scripts/` | log tools, diagram generators, loop analysis, flashing |
| `tests/` | host-side tests |
| `ardupilot/` | starter parameters for the comparison flights |

### Build and flash

Needs `cmake`, an `arm-none-eabi` GCC, `dfu-util` and `pyserial`.

```sh
scripts/fetch_deps.sh                       # FatFs, once
cmake -S . -B build && cmake --build build
scripts/flash.sh                            # over USB DFU
```

Run the host tests with `tests/<name>/run.sh`. **Flash only with the props off**, and check that the motors are
disarmed first; the details are in [`docs/handoff.md`](docs/handoff.md) and [`docs/hardware.md`](docs/hardware.md).

To regenerate the figures and the animation of this page:

```sh
uv run scripts/readme_figures.py
uv run scripts/arducopter_figures.py            # needs the ArduPilot logs, which are not in the repository
uv run scripts/readme_figures.py --gif logs/plot/flight_56_track.mp4 --from 24 --to 36 --width 900
```
