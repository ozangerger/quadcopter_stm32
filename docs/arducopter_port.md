# ArduCopter on the same board: comparison plan

Goal: fly the same airframe with ArduCopter (MatekH743 target) and compare it
with this firmware, with no change to the wiring. Starter parameters:
[`ardupilot/matekh743_quad.parm`](../ardupilot/matekh743_quad.parm).

Status: V4.7.3 flashed 2026-12-15 over DFU, board connects over USB (MAVProxy).
Every parameter name in the `.parm` file exists in the 4.7.3 dump of the board;
the values are untested. The factory dump is in `~/ardupilot_fw/first_connect/`
(outside the repo).

## Why no rewiring

The pin map in [hardware.md](hardware.md) comes from the `MatekH743` hwdef, so
every pin used here has an ArduPilot function. See the table below for what
needs a setting instead of a new wire.

| Item | ArduPilot side |
|---|---|
| ICM42688 on SPI1 + SPI4, DPS310 on I2C2 | auto-detected |
| iBUS on RX6 (USART6) | SERIAL7 here; set its protocol to 23 (RCIN), the default is off |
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
   (first flash includes the bootloader). Downloaded 2026-12-15: ArduCopter
   V4.7.3 stable, sha256 of `arducopter_with_bl.hex` starts `4b500d38`.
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

## Bench results (2026-12-15, V4.7.3, props off)

- Flash over DFU worked; connects over USB as two MAVLink ports (the second,
  SERIAL8, is free for scripts while a GCS holds the first).
- RC: needed `SERIAL7_PROTOCOL 23`. Receiver only sends iBUS frames once the
  transmitter is on. Sticks read 1000-2000.
- Orientation: `AHRS_ORIENTATION 12` (PITCH_180). Tilt test: nose up +28 deg
  pitch, right side down +29 deg roll. `ROLL_180` had both signs wrong.
- 6-position accel calibration done (trim roll -0.37, pitch -1.86, taken on the
  desk, which may not be level; redo the level trim on the airframe).
- Motor test A to D: front-right CCW, rear-right CW, rear-left CCW,
  front-left CW. Matches the output remap. Motors spin at the 1100 us idle.
- Armed stick test: pitch forward, roll right and yaw right move the right
  motors (pitch: rear up; roll: left up; yaw right: S1 and S3 up). `RC2_REVERSED 1`
  is right.
- Arm switch: SwA at 2000 us (down) arms, 1000 us (up) disarms.
- Failsafe: transmitter off gave "Radio Failsafe" within about 1 s, mode LAND
  (9), receiver throttle 900 us, motors on until landed, then disarmed. The
  mode stays LAND after the radio returns; change SwC or reboot to leave it.
  The receiver also drives CH5 to 1000 us (the disarm position) in failsafe.
  Evidence: CH5 went 2000 -> 1000 at the failsafe and the board stayed armed
  for about 5 s (the log shows CH5 low and armed together), then disarmed on the
  desk, probably the landing detector. A working switch disarms at once (SwA up
  disarmed within a second in the stick test), so the aux switch seems to be
  ignored during the failsafe. Source (Copter-4.7.3, `RC_Channel::read_aux`) has
  no failsafe check in that function; the caller `read_aux_all` was not read, so
  the source does not confirm it. Not proven in flight. Insurance, done and
  tested 2026-12-15: the transmitter failsafe for CH5 is saved at 2000 us (SwA
  in the arm position). With the transmitter off, CH5 reads 2000, the failsafe
  fires, the board stays disarmed on the ground and ArduCopter refuses to arm
  ("Radio failsafe on"); when the transmitter returns CH5 goes back to its real
  position. The first try left CH5 at 1000: the save had not taken, so check
  the value after any transmitter change. A repeat run gave the same result, and
  also armed in Stabilize at zero throttle, then transmitter off: "Radio
  Failsafe - Disarming", disarmed at once (the zero-throttle case above).
  Also from the source: in Stabilize, if throttle is already at zero when the
  failsafe fires, `should_disarm_on_failsafe` disarms instead of landing. With
  throttle above zero it lands (the zero flag needs 400 ms).
- Initial tuning for 10" props set (see the end of the `.parm` file): gyro
  filter 40 Hz, accel filter 10 Hz, roll/pitch acceleration limit 1100, yaw 200,
  thrust expo 0.65, hover 0.25 with learning, altitude gains from hover, raw
  IMU logging on. Rate PID gains are the 5-inch defaults on purpose (the docs
  call them usually safe for a first hover); halve all six if it oscillates.
  Harmonic notch stays off until a hover log exists.
- Not done: props-on checks, vibration, hover, notch, PID tuning.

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
