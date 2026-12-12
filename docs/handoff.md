# Handoff: where things stand (2026-12-12)

Read this first, then [control.md](control.md) and [rig_test.md](rig_test.md).

## Working and checked on the bench

- Both IMUs, attitude estimate, iBUS receiver, level-trim calibration from SwC.
- S1–S4 drive M1–M4 in order; spin directions correct; ESCs calibrated.
- Arming on SwA, stabiliser driving the motors inside tether limits
  (1150–1650 µs per motor, 1550 µs average), tilt and rate cut-offs, hardware watchdog.
- Battery monitor, matches a multimeter at one point (11.9 V).
- Props on, strapped down: all four start together, up to full stick.
- Not flown. Not tuned.

## Current test setup

Broomstick across two chairs, **along the M2–M4 arm**, so M1 and M3 are the free
motors. Both sides supported to limit rocking to about 20° each way.

## Next step: first logged tuning run

No tuning log has been read yet. Rig settings and the log live in RAM only and
are lost when the board loses power, so set them up again:

1. Battery unplugged, console open, type `RIG!`, then `x` `x` (arm axis), then
   `1` `+` `+` (rate P 0.0225). Integrator stays off on this axis.
2. Transmitter off, plug in the battery. USB can then be unplugged and plugged
   back in while the battery stays connected.
3. Run as in rig_test.md, plug USB back in, type `l` while disarmed.

## Tethered tests

- Output limits raised to 1550 us average / 1650 us per motor (they could not
  lift the quad at 1400/1500). First tethered lift done 2026-12-12, then a
  cut-off; no record of it, the USB cable was unplugged.
- Normal mode now keeps a flight log on the board: see
  [flight_log.md](flight_log.md). Type `l` after the run with USB plugged in.
- **Wiring fix (2026-12-12, after the logs below):** S1–S4 had been driving M4,
  M3, M2, M1 (mirrored), so roll and yaw were positive feedback. Signal leads
  swapped (S1↔S4, S2↔S3); yaw runaway gone in a test. The rig tuning and the
  first two flight logs were taken with the mirrored wiring, so their
  conclusions about gain and rig balance do not apply. Redo them.
- First flight log (2026-12-12; mirrored wiring, see above): yaw was weak (P-only, no integrator): the quad
  turned CCW once light, the yaw output went to about 137 us per motor. Roll
  crept to 15 degrees and pitch ran away to 16 degrees as it lifted; SwA cut it
  at 16 s. Default gains changed after that: roll/pitch rate P 0.0337, angle P
  4.5, yaw rate P 0.2 (they were 0.01, 3, 0.1). Not yet flown with them.
  After the wiring fix they were reset to rate P 0.02, angle P 3, yaw P 0.1 and
  need to be tuned again.
- Third flight log (correct wiring, rate P 0.02, angle P 3, yaw P 0.1): it got
  light at about 1385 us average (hover is around 1385-1425, not 1500-1600),
  attitude held within about +-7 deg while light, no runaway. Two problems: a
  40 Hz pitch vibration amplified by the D term, and a steady yaw drift of about
  -24 deg/s (P-only). Next defaults: roll/pitch D 0, yaw P 0.2.
- Fifth flight log (D 0, yaw P 0.2): pitch chatter gone, yaw drift halved, but a
  steady lean of about +7 roll / +7 pitch that P-only cannot remove. Note: that
  lean is right side down / nose up, which would tilt thrust right and back, but
  the quad drifted front-left. Signs checked by hand on the bench (right side
  down: roll +, M1/M2 touch ground; nose up: pitch +, M1/M4 lift), so the
  estimate is probably biased in flight (accel vibration), not mis-signed. Motor order and spin directions re-checked after the wiring fix:
  S1-S4 = M1-M4 = CCW, CW, CCW, CW. Integrator now runs in normal mode, only
  above 1390 us average (so it cannot wind up on the ground): roll/pitch I 0.02
  limited to 15 us, yaw I 0.05 limited to 60 us. Not flown yet.
- Sixth/seventh flight logs: integrator works (roll lean 8 -> 2-5 deg) but the
  pitch integrator hit its 15 us limit at +11 deg lean. The centre of gravity is
  off by about 1.5 cm toward the rear-right (rear motors need about 35 us more
  than front), the quad drifts toward M4. The controller has to absorb that, so
  roll/pitch I limit is now 50 us, I 0.04, frozen beyond 20 deg tilt.

## Open

- First gains are very soft (about 10 µs for a 20° tilt).
- Measured roll crept from 0.7° to 4° during a strapped full-throttle run and
  read 0.5° afterwards: quad moving in its ties, or vibration upsetting the
  estimate. Not resolved.
- A full roll happened on the broomstick with motors off (gravity).
- Integrator only runs in rig roll/pitch mode. No buzzer fitted.
- Host tests for arming, controller, rig and battery logic were run from a
  temporary folder and are not in the repository.

## Working from macOS (build and flash checked)

- Needs `dfu-util` (`brew install dfu-util`), `cmake`, an `arm-none-eabi` GCC
  and `pyserial`. Homebrew Python refuses a global pip install, so use a venv:
  `python3 -m venv .venv-tools && .venv-tools/bin/pip install pyserial`.
- Run `scripts/fetch_deps.sh`, then `cmake -S . -B build && cmake --build build`.
  `build/` and `third_party/` are not in git; `cmake/` and `linker/` are.
- Flash with `scripts/flash.sh`. It finds `/dev/cu.usbmodem*` by itself (or set
  `PORT=<port>`) and uses `.venv-tools` for pyserial. Or hold BOOT while
  plugging in USB and run
  `dfu-util -a 0 -d 0483:df11 -s 0x08000000:leave -D build/fw.bin`.
- Console: `.venv-tools/bin/python -m serial.tools.miniterm <port> 115200`.
  The serial console itself has not been tried from macOS yet.
