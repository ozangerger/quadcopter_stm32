# ArduCopter on the same board: comparison plan

Goal: fly the same airframe with ArduCopter (MatekH743 target) and compare it
with this firmware, with no change to the wiring. Starter parameters:
[`ardupilot/matekh743_quad.parm`](../ardupilot/matekh743_quad.parm).

Status: **plan only**. Nothing has been flashed yet. Every parameter name and
value in the `.parm` file is from memory and must be checked against the
ArduCopter version that is loaded (the GCS shows an unknown name as an error).

## Why no rewiring

The pin map in [hardware.md](hardware.md) comes from the `MatekH743` hwdef, so
every pin used here has an ArduPilot function. See the table below for what
needs a setting instead of a new wire.

| Item | ArduPilot side |
|---|---|
| ICM42688 on SPI1 + SPI4, DPS310 on I2C2 | auto-detected |
| iBUS on RX6 (USART6) | default RC serial port; check the protocol is iBUS/auto |
| S1–S4 on PB0, PB1, PA0, PA1 | motor outputs; normal PWM, not DShot, 400 Hz |
| VBAT on PC0 | analog battery monitor; multiplier 10.91 (measured, see `board.h`) |
| SD card | ArduPilot dataflash log (FAT card) |

Needs a setting, not a wire:

- **Motor order.** ArduPilot Quad X is M1 front-right, M2 rear-left, M3
  front-left, M4 rear-right. Here S1 = front-right, S2 = rear-right, S3 =
  rear-left, S4 = front-left. Spin directions already agree (checked in
  [motor_test.md](motor_test.md)), so only the output functions change:
  S1→motor 1, S2→motor 4, S3→motor 2, S4→motor 3.
- **Pitch stick.** Here stick up reads 2000 µs. ArduPilot wants forward stick
  low, so reverse CH2.
- **Board orientation.** The chip-to-body mapping measured on the bench
  differs from the hwdef rotation by a 180° pitch. Probably `AHRS_ORIENTATION`
  = pitch 180. Confirm with the attitude display before arming.
- **No compass, no GPS.** Disable the compass; Stabilize and AltHold do not
  need either. Position hold needs the optical-flow work that comes later.

## What to know about the current firmware first

- The level trim is **not** stored in flash (only RAM; `cal_manager.c` has no
  flash write), although [calibration.md](calibration.md) says "MCU flash".
  So flashing ArduPilot loses nothing that was stored, and ArduPilot's
  parameter pages cannot collide with it. Fix the doc when convenient.
- Before the swap: note the commit of the firmware that was last flown, keep
  its `build/fw.bin` and `fw.elf`, and keep the logs. Going back is a DFU flash
  of that file.
- The link-loss draft (`src/failsafe.*`) is uncommitted and untested. It is not
  part of the comparison. Fly the last flown build as the reference.

## Steps

1. **Back up.** Commit hash and `fw.bin` of the last flown build, saved.
2. **Download** the `MatekH743` Copter stable build, the `_with_bl` file
   (first flash includes the bootloader). Record the version here.
3. **Flash** over DFU (BOOT + USB). Connect with QGroundControl or MAVProxy.
4. **Load** the `.parm` file, props off. Check every parameter was accepted.
5. **Bench, props off, no battery:**
   - attitude display follows the board when tilted (orientation setting)
   - RC calibration; stick directions and the three switches
   - accel 6-position calibration, then level trim
   - battery voltage matches the multimeter
   - pre-arm messages: read each one, do not just disable the checks
6. **Bench, battery in, props off:** motor test per motor. Each spins the right
   motor in the right direction. Check the front-left motor again (ArduPilot
   motor 3): in this firmware's tests it was 16 % slower and vibrated.
7. **Tethered or low hover** in Stabilize. Then AltHold.
8. **Tune:** initial-tuning-parameters calculator for 10" props, harmonic
   notch from the log, then AutoTune.

## How to compare

Same battery, props, mounting and weather. Same manoeuvres: hover for 60 s,
roll and pitch steps, altitude steps. Compare the ArduPilot log with
`logs/flight_NN.csv` on the same plots (gyro rate, attitude error, motor
outputs, hover throttle). Record each flight in [flight_log.md](flight_log.md).

## Open questions

- Which ArduCopter version, and does the SimonK ESC at 400 Hz behave
  (no desync, no stutter at low throttle)?
- Spin-up thresholds (`MOT_SPIN_ARM`, `MOT_SPIN_MIN`) for SimonK: unknown,
  find them on the bench.
- Are the raw IMU logs on (needed for the notch and for replay-style analysis)?
- Do the existing replay scripts need a converter from the ArduPilot `.bin`
  log?
