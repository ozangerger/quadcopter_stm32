# On-board flight log

For runs with the USB cable unplugged (lifted or tethered tests). Works in
normal mode; the rig has its own log (`l` in rig mode, see rig_test.md).

## How it works

- While armed with the throttle stick up, a sample is stored every 20 ms
  (50 Hz), the last 100 s are kept. Time armed with the stick down is not
  logged, so it cannot push the flight out of the ring; `ms` counts samples.
- Logging stops at disarm, so **the last sample is the moment of the cut-off**.
  The reason of the last disarm (`SwA`, `tilted too far`, `rotating too fast`,
  `radio link lost`, ...) is printed above the data.
- The log is cleared at the next arm. It lives in RAM only: power loss or a
  reset (also flashing) erases it. Keep the battery connected after the run.

## Reading it

Disarmed, plug in USB, open the console and type `l`. Save the output and keep
the lines starting with `F,`.

Columns: `ms` since the start of the kept part; `roll`, `pitch` (deg, level trim
applied); `sp_roll`, `sp_pitch` (angle wanted, deg); `gyro_r`, `gyro_p` (raw,
deg/s); `rate_r`, `rate_p` (filtered, deg/s); `tq_r_us`, `tq_p_us` (controller
output for roll and pitch, us per motor); `gyro_z`, `sp_z`, `rate_z` (yaw rate
raw, wanted and filtered, deg/s); `tq_y_us` (yaw output, us per motor); `int_r_us`, `int_p_us`, `int_y_us` (the
integrator part of the roll, pitch and yaw output, us per motor); `thr_us` (average throttle request);
`m1`..`m4` (pulses sent, us); `vbat` (V, shows the sag under load).

Estimate diagnostics (added to find out whether vibration biases the attitude):
`acc_roll`, `acc_pitch` (deg, from the accelerometer alone, averaged over the
20 ms period, level trim applied); `acc_norm_mg` (mean |accel|, 1000 = 1 g);
`acc_vib_mg` (std of |accel| in the period, in mg: vibration level);
`acc_used` (samples of the 10 that passed the 1 g gate); `i2_roll`, `i2_pitch`
(IMU2 with its own filter, deg). If `acc_roll`/`acc_pitch` or `i2_*` move away
from `roll`/`pitch` as throttle rises, the fused angle is being biased.
`baro_cm`: height from the DPS310 (I2C2, 32 Hz, console key `u` shows it live) above the
pressure it read while disarmed (the reference follows the weather with a 5 s time
constant until arming, then it is frozen). The last value is repeated between samples.
`alt_cm`, `vz_cms`: fused height and climb rate; `alt_tgt_cm`, `alt_dthr_us`, `alt_hold`: altitude hold
target, the collective it adds and its state (see control.md). The identification capture (`k`) is now 6 s long.

`l` refuses while armed. It does nothing in rig mode, where it prints the rig
log instead.

## Raw capture for the vibration FFT (`g`)

While armed with the throttle stick up, the last 2048 samples at 1 kHz (2 s,
so mostly the landing) of gyro (bias removed, unfiltered), accelerometer and
throttle are kept in RAM. After disarm press `g`: lines
`R,i,gx_dps,gy_dps,gz_dps,ax_mg,ay_mg,az_mg,thr_us,gyf_dps` (the last is the
filtered pitch gyro).
Take an FFT per throttle band to see where the motor and frame vibration sits,
then set a throttle-tracking notch. Same lifetime rules as the flight log
(`l`): RAM only, cleared at the next arm.

## Accelerometer low-pass

The attitude filters (both IMUs averaged for the controller, IMU2 alone for the log) now get the
accelerometer through a 15 Hz 2nd-order low-pass (`src/estimation/lpf2.h`), and the
1 g gate is +-0.25 g on the filtered value. Before, only about 1 sample in 10
passed the gate above 1380 us, so in flight the estimate was almost gyro only.
Side effect to watch: in a hover the filtered accel points along the thrust axis,
which the filter treats as level, so it now pulls a real tilt toward zero with a
time constant of about 1 s (`ATT_KP`).

## Identification capture (`k`)

For fitting the motor lag (docs/control.md, "Motor lag"). While armed with the throttle stick up,
the last 20 s are kept at 250 Hz, each sample the mean of 4 samples at 1 kHz. After a disarm, `k`
prints `I,ms,gx_dps,gy_dps,gz_dps,ax_mg,ay_mg,az_mg,thr_us,m1..m4,tq_r_us,tq_p_us,tq_y_us,
sp_roll,sp_pitch,sp_z`. The inputs are the motor pulses (µs), the torque commands and the
setpoints; the responses are the raw gyro (bias removed, not notch-filtered) and the
accelerometer. `thr_us` is the stick collective. It is cleared at each arm and lives in RAM
only. The raw 1 kHz capture (`g`) is now 2 s (2048 samples) to make room.

Test: hover tethered at 0.5–1 m for 3 s with the sticks centred, then 5 quick roll snaps of
about ±8° (hold about 1 s, rest 1–2 s), then 5 pitch snaps, then disarm within a few seconds.
A second flight for the collective: hover, then 3 small throttle bumps of about 10 µs.

## SD card log

Automatic: there is nothing to type. Code: [src/storage/sdlog.c](../src/storage/sdlog.c). The card
needs a FAT32 partition with an MBR table (on a Mac: MS-DOS (FAT), Master Boot Record).

| When | What the board does |
|---|---|
| Power-up | mounts the card, pre-allocates `LOGnnnn.BIN` (64 MB, contiguous), test-writes it |
| Armed | 250 records per second to that file, throttle stick low included |
| 1 s after disarm | cuts the file to its length and prepares the next one |

One file per arming, at most 16 minutes. Bench armings make files too. A prepared file that was
never used is reused at the next power-up. Old logs are never deleted.

**Check before flying:** key `h` or `s` shows `SD log: ready, next LOGnnnn.BIN`, or why it is off.
Without a card or after an error the quad flies as before, with no SD log; nothing on the LEDs
says so. The RAM log (`l`) works as before either way.

A record holds the columns of `l`, plus `gx_dps`, `gy_dps`, `gz_dps` (unfiltered, bias removed)
and `ax_mg`, `ay_mg`, `az_mg`, each the mean of the 4 samples in the record. The attitude
diagnostics (`acc_*`, `i2_*`, `baro_cm`, `alt_*`) change every 20 ms. `ms` is the time since
arming. The file also holds the gains, the level trim and why the run ended.

Format version 2 also records the receiver channels as received (`rc_roll`, `rc_pitch`, `rc_thr`,
`rc_yaw`, `rc_swa` = arm, `rc_swc` = calibration, `rc_swb` = altitude hold, `rc_ch8`..`rc_ch10`),
`rc_ok` (link up) and `yaw` (deg, drifts). Version 1 files lack these.

Format version 3 (256-byte records; 1 and 2 have 128) also stores every 1 kHz sample of both IMUs,
and the gyro bias of each in the header. They are converted to `logs/imu/flight_NN.csv`, about
10 MB per 100 s, not committed:

| Column | |
|---|---|
| `ms` | time since arming, as in the flight's CSV |
| `t1_us`, `t2_us` | when IMU1 and IMU2 were read, microseconds, wraps at 65536 |
| `ok1`, `ok2` | the read worked (if not, its values are not data) |
| `new1`, `new2` | the chip had put out a new sample since the last read; 0 = the same one again |
| `g1x..g1z`, `g2x..g2z` | gyro, deg/s, body axes, boot bias removed, not filtered |
| `a1x..a1z`, `a2x..a2z` | accelerometer, g, body axes, not filtered, no level trim |
| `temp1_c`, `temp2_c` | chip temperature, once per 4 rows |
| `use1`, `use2` | this IMU went into the estimate (both 1 normally; control.md, two IMUs and fallback). 0 in files recorded before the fallback |

The `g1x..` and `g2x..` columns are each chip as read; IMU2 is not turned into IMU1's axes there.
In the flight CSV, `gx..az` and the angles are the combination that flew, and `i2_*` is IMU2 alone.

Both chips are read back to back at the start of each 1 ms tick. Each runs on its own clock, so a
sample is up to 1 ms old when read. Key `o` (disarmed, takes 5 s) measures each chip's sample rate
by the MCU clock and shows how many reads found no new sample.

First measurement (2026-12-13, bench): IMU1 987.4 samples/s, IMU2 1012.8. Read once a millisecond,
IMU1 therefore repeats about 13 samples a second (`new1` = 0) and IMU2 loses about 13, and the age
difference between their samples runs through the whole millisecond about 25 times a second.

**Reading it over USB:** plug the board in, disarmed, close any serial terminal, then

```sh
scripts/sdpull.py                  # needs pyserial; on the Mac: .venv-tools/bin/python scripts/sdpull.py
```

It fetches the logs not fetched before into `logs/sd/` and writes `logs/flight_NN.csv`, one per
arming (`--min-seconds 5` makes no CSV for short bench runs). Arming or a key press stops a
transfer; run it again.

**Or with a card reader:** power the board off, move the card to the computer, then
`scripts/sdlog2csv.py /Volumes/FLIGHT/LOG0001.BIN`.

**Power lost while armed** (or right after, before the file is cut): the file stays 64 MB. The
converter reads up to the last good record; about 0.2 s before the cut is missing.

In flight the loop only copies records into a 64 KB ring; blocks go to the card by DMA, and the
loop never waits. A card that stalls for more than about 1 s loses records (the converter counts
them). A write that fails stops the log until the next file.

Test on a PC (logger, FatFs and converter against a disk image): `tests/sdlog/run.sh`.

### Barometer events

In flights 32 and 38 the barometer reading stepped by 82 m and 66 m between two samples, stayed
there and kept updating. The cause is not known.
[src/estimation/baro_guard.c](../src/estimation/baro_guard.c) now watches every reading for a step
of more than 100 Pa (about 8 m; flight noise reaches 3 m):

- While armed, readings that far from the last accepted one are not used. The altitude hold then
  releases after 300 ms and cannot engage until the reading returns or you disarm. `baro_cm` in the
  log still shows the raw reading.
- The step is recorded: the 4 readings before it and the 4 from it on (raw bytes, ready flags,
  pressure), temperature on both sides, registers 0x06-0x09 read back, and the I2C counts. Up to 4
  per arming.
- The SD log gets it as a record of type 4; `scripts/sdlog2csv.py` writes it as `# baro step` lines
  above the CSV columns. Key `u` shows the last one since boot, armed or not.

The registers should read PRS_CFG `53`, TMP_CFG `20` or `a0`, MEAS_CFG `x7` (top bits are the
ready flags) and CFG_REG `00`. PC test: `tests/baroguard/run.sh`.

## Replaying a log in 3D (Rerun)

```sh
pip install rerun-sdk                        # once; written with 0.46.1
scripts/log2rerun.py logs/flight_52.csv      # without a file: the newest flight
rerun logs/plot/flight_52.rrd
```

The drone takes the logged roll, pitch and yaw at a cleaned-up barometer height (`replay_cm` in the height plot, next to the raw `alt_cm`), the thin green outline is
the roll and pitch setpoint, and the arrows are the motor commands (front red, rear blue). The plots
share its time line. The log has no horizontal position, so the drone stays above one spot; the
height is as rough as the barometer and the yaw drifts.

For the 3D drone the height is averaged over 1 s, held at zero until take-off (guessed from the
throttle) and after the motors stop, and the drift between the two is taken out. It is for viewing:
use `alt_cm` for any analysis.

## Video of a flight

```sh
uv run scripts/log2video.py logs/flight_41.csv                                   # no footage
uv run scripts/log2video.py logs/flight_55.csv --video clip.mp4 --motors-at 7.3  # with footage
```

A 16:9 video in real time: your footage beside the 3D attitude, the last 8 s of roll and pitch control command
against actual, both sticks and the modes.
`--motors-at` is the time in the footage at which the motors start. `--from` and `--to` (seconds since
arming) cut a part. `uv` installs what the script needs.

**The path without footage is an estimate, not a measurement** (the logs hold no position). Tilt
gives a horizontal acceleration, the drag is 0.2 1/s (from the horizontal accelerometer readings of
flights 33 to 54: 0.07 to 0.30), and the average tilt and drift slower
than 20 s are removed. It can show back-and-forth movements of a few seconds, not where the drone
ended up. On flight 42 it gives about the +-2 m the pilot remembered.

For footage: phone on a fixed stand behind the drone, landscape, 1080p, sound on, one take from
before arming to after disarming.

Alt hold and height help come from the logged `alt_hold` state; the delay predictor is shown only for
flight 44, the one flight where its switch is known from the log.

## Measuring the path with two cameras

`scripts/triangulate.py` checks the estimated path above against a measurement. With two fixed
cameras filming the same flight (synchronised as for `log2video.py`) it finds the drone in each frame,
works out where the cameras stand from those sightings, and takes the scale and the vertical from the
lens heights above the floor (`--height1`, `--height2`) and the drone's resting place at the start.
Focal lengths are in pixels for a picture 960 px wide (`--focal1`, `--focal2`), taken from the lens.

    uv run scripts/triangulate.py logs/flight_55.csv --video1 IMG_2744.MOV --motors-at1 70.19 \
        --video2 dji.mp4 --motors-at2 68.44 --from 3 --to 83

Settings used: iPhone ultra-wide (focal 400) and DJI Osmo Pocket 3 (560), lenses 0.657 and 0.655 m up.
The estimate, turned and shifted by one fitted angle and offset, against the cameras (rms error, and how much
the path itself moves): flight 55 0.27 m (0.61 m), flight 56 0.27 m (0.52 m), flight 57 0.29 m (0.34 m, a
hover with yaw turns, so there is little to follow). Other plausible focal lengths change the error by
0.05 m or less. The cameras' distance apart is not pinned down by the drone alone (1.3 to 2.3 m depending
on the focal lengths on flight 55), so treat absolute positions as good to about +-20%. The drone can only
be measured where both cameras see it, below about 1.2 m. Near the edge of the picture the simple lens
model is a few pixels off; the resting place at the start is therefore taken from all sightings in its
window, not only those that fit.

## Replaying a log (PlotJuggler)

```sh
scripts/log2plot.py                        # newest logs/flight_NN.csv
scripts/log2plot.py logs/flight_29.csv     # or a chosen one; `k` and `g` captures work too
```

It writes `logs/plot/<name>.csv` (time in seconds, no comment lines) and `<name>.xml`, and prints
the command to open them:

```sh
ros2 run plotjuggler plotjuggler -l logs/plot/flight_29.xml
```

Tabs: attitude against setpoint, one per control axis (below), remote sticks and switches, motors
and torques, gyro and accelerometer, battery and height. Plots for columns a log does not have are
left out. Use the time slider or the play button at the bottom to step through the flight.

**Roll, Pitch and Yaw control.** The board logs only part of what the controller computes, so
`log2plot.py` rebuilds the rest from the log and the constants at the top of the script (keep them in
step with `src/controller.c`). SD card logs only: it needs the gains in the header.

| Column (roll; pitch alike) | |
|---|---|
| `roll_angle_p_dps` | rate asked for by the angle error (angle P) |
| `roll_ff_dps` | rate asked for by the stick movement (feedforward) |
| `roll_rate_sp_dps` | their sum, limited: what the rate loop is told to do |
| `roll_gyro_dps` | what it measured (50 Hz low-pass; `rate_r` under a clearer name) |
| `roll_p_us`, `int_r_us`, `roll_d_us` | rate P, I (as logged) and D, in µs of motor command |
| `tq_r_us` | the total, as logged |
| `roll_rest_us` | total minus P, I, D: how far the rebuild is off, about 1 µs rms |

| Column (yaw) | |
|---|---|
| `yaw_stick_dps`, `yaw_hold_dps` | the two parts of `sp_z`: the stick, and the heading hold correction |
| `yaw_p_us`, `int_y_us`, `yaw_bias_us` | rate P, I, and the throttle-dependent yaw bias |
| `yaw_rest_us` | total minus those: near zero unless the yaw torque hit its limit |

The feedforward gain is not in the log. The script takes it from the flight number (0.6 up to flight
42, then 0.45); `--ff` overrides it.

The tabs come from [scripts/plotjuggler.xml](../scripts/plotjuggler.xml) (PlotJuggler 3 format,
checked with 3.17.2; not tried with PlotJuggler 4). To change them, edit that file.
