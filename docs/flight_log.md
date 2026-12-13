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

While armed with the throttle stick up, the last 8192 samples at 1 kHz (8.2 s)
of gyro (bias removed, unfiltered), accelerometer and throttle are kept in
RAM. After disarm press `g`: lines `R,i,gx_dps,gy_dps,gz_dps,ax_mg,ay_mg,az_mg,thr_us`.
Take an FFT per throttle band to see where the motor and frame vibration sits,
then set a throttle-tracking notch. Same lifetime rules as the flight log
(`l`): RAM only, cleared at the next arm.

## Accelerometer low-pass

The attitude filters (IMU1 for the controller, IMU2 for the log) now get the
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
