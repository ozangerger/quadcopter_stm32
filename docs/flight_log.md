# On-board flight log

For runs with the USB cable unplugged (lifted or tethered tests). Works in
normal mode; the rig has its own log (`l` in rig mode, see rig_test.md).

## How it works

- While armed with the throttle stick up, a sample is stored every 10 ms
  (100 Hz), the last 30 s are kept. Time armed with the stick down is not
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

`l` refuses while armed. It does nothing in rig mode, where it prints the rig
log instead.
