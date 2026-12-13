# Handoff: where things stand (2026-12-13)

Read this first, then [control.md](control.md), [flight_log.md](flight_log.md) and [hardware.md](hardware.md).

## State

- The quad flies free (no tether at the moment), stable, in 60–100 s flights. The attitude loop,
  mixer, battery compensation, yaw bias, tilt compensation, notch filter and anti-windup are all
  described in control.md and have been flown (flights 8, 12–23 and 25–29 are tabs in
  the report artifact "Quadcopter Test Reports"; tests 9–11 were dropped from it to stay under the
  256 KB page limit).
- Limits in use: average throttle 1590 µs at 11.1 V (scaled by battery voltage), per motor
  1700 µs. SwA up stops everything; tilt > 45°, roll/pitch rate > 250 °/s, link loss, gyro loss
  and motor stall disarm.
- Main remaining difficulty: altitude. In flight 27 the pilot moved the throttle 40–60 µs in
  almost every 2 s window. Roll/pitch stick work is light.

## Altitude (new, flown once)

- DPS310 barometer on I2C2 (src/drivers/baro.c, i2c.c): 32 Hz, ±2.5 cm on the bench, ±20–30 cm
  per sample with the motors running. Console key `u`. I2C start-up now frees a stuck bus and
  retries (the baro was once "not found" after a power-on reset).
- Altitude hold (src/estimation/alt_hold.c, documented in control.md): switch SwB = CH7 above
  1700 µs, engages only above 0.80 m, stick commands climb rate. Flight 29 was the first test
  (23 s in hold): smooth, but slow to reach the target, the target crept, and handing back made
  it sink 1.1 m/s. Fixed in the build flashed afterwards (integrator 25, dead band ±80 µs,
  3 s hand-back); that version has not flown yet. Try it next.
- Lidar: two Pololu VL53L1X (POL3415) ordered, arriving about 3 days after 2026-12-12. Plan: it
  replaces the baro as the height reference below 4 m. Needs the SDA/SCL pad pins of this
  board (not confirmed; the baro uses I2C2 PB10/PB11).

## SD card logging (in progress)

### Done

- Stage 1, checked on the bench 2026-12-13: src/drivers/sdmmc.c identifies the card and reads
  single sectors by polling (console key `s`, disarmed only; nothing runs at boot or in flight).
- Card: 15.2 GB SDHC, 31116288 sectors, 4-bit bus at 25 MHz (kernel clock PLL1Q 100 MHz), pins
  PC8–PC11 data, PC12 clock, PD2 command (AF12). Insert or remove it with the board unpowered.
- The card still has the Raspberry Pi layout (partition 1 FAT32 512 MB, partition 2 ext4).
- There is **no write function yet**, and no error recovery after a failed transfer.

### Next steps, in order

1. **Reformat the card (user, on the Mac; erases everything on it).** `diskutil list`, identify
   the external 15.5 GB disk by size and name, then
   `diskutil eraseDisk FAT32 FLIGHT MBR /dev/diskN`, eject, put it back in the board. Check
   with key `s`: signature 55aa, partition 1 type 0b or 0c, partition 2 type 00.
2. **Stage 2, files.**
   - Add `sd_write_block` (CMD24, then wait for the card to stop being busy) and multi-block
     write (CMD25 + CMD12) to sdmmc.c. Test with write, read back, compare on a scratch sector
     inside a test file, not on raw sectors.
   - Add FatFs (elm-chan.org, R0.15 or later, pinned in scripts/fetch_deps.sh), with a
     `diskio.c` on top of sdmmc.c. Set `FF_USE_EXPAND 1`.
   - Console command (disarmed only): mount, write a test file, read it back, list the root.
   - Done when the Mac can open that file.
3. **Stage 3, recording in flight.** The 1 kHz loop must never wait for the card.
   - While disarmed: create `LOGnnnn.BIN`, pre-allocate it contiguous with `f_expand` (64 MB),
     note its first sector.
   - Armed: the loop only puts binary records into a RAM ring; a state machine in the main loop
     sends full blocks to the card with the SDMMC internal DMA and polls for completion. No FatFs
     calls while armed.
   - At disarm: flush the last block, then `f_lseek` + `f_truncate` to the real length, and
     prepare the next file.
   - Rate 250 Hz, same fields as the RAM flight log (about 90 bytes, 23 kB/s). Give each record a
     magic word and a sequence number, so a file left untrimmed by a power cut can still be read.
   - Ring of at least 32 kB (about 1.4 s of card stall). Put it in AXI SRAM (`.ram_d1`): the DMA
     cannot use DTCM. About 80 kB is free there; the D-cache is off, so no cache maintenance.
     Count dropped records.
   - Keep the RAM flight log and `l` as they are, as the fallback.
   - Bench test first: props off, arm, run for minutes, check for dropped records and that the
     control loop timing is unchanged.
4. **Stage 4, converter.** A Python script that turns `LOGnnnn.BIN` into a CSV with the same
   column names as `l`, saved in logs/ under the next flight number.

## Logs

Flights 1–29 are saved in [../logs/](../logs/README.md) (about 14 MB, not committed unless the
git log says so). The board's own log is in RAM, so pull it after each flight and add it there.

## Proposed, not built

- Per-motor cap 1750 µs: in flight 26, positive yaw reached only 46 of 89 °/s because the CCW
  pair already carries about 95 µs of yaw bias in hover and M1 sat on the 1700 µs cap.
- Check that all four props are the same model (a 95 µs CCW/CW gap is large).
- Smith predictor or setpoint prediction for the 52–56 µs torque path delay.

## Working notes

- Flash with scripts/flash.sh; it always prints "dfu-util: Error during download get_status",
  then "Flash OK". Every flash resets the level trim to 0.00/0.00. Confirm the board is disarmed
  first (console key `c`, motors 1000 and SwA up). The first command after a reconnect sometimes
  prints nothing; send it again.
- The flight log (key `l`) lives in RAM and is lost at power-off or flash. Pull it right after
  each flight.
- Nothing here is committed unless the git log says so; the user commits.

## History (older, partly superseded)

### Tethered tests (2026-12-12)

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
