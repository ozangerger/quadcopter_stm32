# Logs from the quadcopter

Pulled over USB after each run (console keys `l`, `k`, `g`); the board keeps them in RAM only.
Flights from 30 on come from the SD card (`scripts/sdpull.py`). Columns are described in [../docs/flight_log.md](../docs/flight_log.md); later flights have more columns.
The numbers match the tabs of the "Quadcopter Test Reports" artifact.

| Flight | File | ms per sample | Length | Battery V | Ended by | What was tested |
|---|---|---|---|---|---|---|
| 1 | `flight_01.csv` | 10 | 18 s | 11.88 → 11.81 | SwA | first tethered lifts; mirrored S1-S4 wiring, conclusions do not apply |
| 2 | `flight_02.csv` | 10 | 23 s | 11.86 → 11.80 | SwA | mirrored S1-S4 wiring, conclusions do not apply |
| 3 | `flight_03.csv` | 10 | 21 s | 12.54 → 12.48 | SwA | first log with correct wiring (rate P 0.02, angle P 3, yaw P 0.1) |
| 4 | `flight_04.csv` | 10 | 30 s (buffer full: start missing) | 12.41 → 12.47 | SwA | not recorded |
| 5 | `flight_05.csv` | 10 | 11 s | 12.47 → 12.33 | SwA | rate D 0, yaw P 0.2 |
| 6 | `flight_06.csv` | 10 | 6 s | 12.40 → 12.29 | SwA | not recorded |
| 7 | `flight_07.csv` | 10 | 17 s | 12.40 → 12.27 | SwA | not recorded |
| 8 | `flight_08.csv` | 10 | 15 s | 12.36 → 12.19 | SwA | tethered lift-off |
| 9 | `flight_09.csv` | 10 | 27 s | 12.31 → 12.07 | SwA | attitude estimate diagnostic |
| 10 | `flight_10.csv` | 10 | 16 s | 12.25 → 12.16 | SwA | accelerometer low-pass, raw vibration capture |
| 11 | `flight_11.csv` | 10 | 19 s | 12.22 → 12.04 | SwA | throttle-tracked gyro notch, weak accel gain in flight |
| 12 | `flight_12.csv` | 10 | 13 s | 12.18 → 12.04 | SwA | radio trims set against the drift |
| 13 | `flight_13.csv` | 10 | 30 s (buffer full: start missing) | 12.05 → 11.84 | rotating too fast | stick-flown hover with fine trims |
| 14 | `flight_14.csv` | 10 | 31 s | 12.07 → 11.86 | SwA | angle feedforward and rate P 0.03 |
| 15 | `flight_15.csv` | 10 | 50 s (buffer full: start missing) | 11.98 → 11.73 | SwA | rate gains +50%, level trim, radio yaw trim |
| 16 | `flight_16.csv` | 10 | 50 s (buffer full: start missing) | 11.59 → 11.53 | SwA | feedforward 0.6, the longest flight |
| 17 | `flight_17.csv` | 10 | 50 s (buffer full: start missing) | 11.66 → 11.34 | rotating too fast | throttle curve, feedforward 0.3, rate I 0.04 |
| 18 | `flight_18.csv` | 10 | 37 s | 11.53 → 11.27 | SwA | feedforward 0.6, rate P 0.035 |
| 19 | `flight_19.csv` | 10 | 50 s (buffer full: start missing) | 11.17 → 11.06 | SwA | yaw bias in the mixer, gyro low-pass 50 Hz |
| 20 | `flight_20.csv` | 10 | 20 s | 12.51 → 12.21 | SwA | cap-aware mixer, fresh battery |
| 21 | `flight_21.csv` | 10 | 50 s (buffer full: start missing) | 12.04 → 12.01 | SwA | battery compensation, a cool flight |
| 22 | `flight_22.csv` | 20 | 71 s | 12.12 → 11.62 | rotating too fast | yaw limit near the cap, 100 s log |
| 23 | `flight_23.csv` | 20 | 23 s | 11.66 → 11.28 | rotating too fast | roll and pitch snaps for the motor lag fit |
| 24 | `flight_24.csv` | 20 | 48 s | 11.60 → 11.14 | rotating too fast | throttle bumps, thrust-path identification |
| 25 | `flight_25.csv` | 20 | 100 s (buffer full: start missing) | 12.27 → 12.00 | SwA | corrected thrust constants, a 100 s flight |
| 26 | `flight_26.csv` | 20 | 97 s | 12.20 → 11.68 | rotating too fast | caps raised to 1590 / 1700 µs, a 97 s flight that ended at touchdown |
| 27 | `flight_27.csv` | 20 | 70 s | 11.99 → 11.59 | SwA | integrator anti-windup, a 70 s flight |
| 28 | `flight_28.csv` | 20 | 59 s | 11.83 → 11.43 | SwA | barometer height logged, a climb to 2.1 m in a 59 s flight |
| 29 | `flight_29.csv` | 20 | 77 s | 11.71 → 11.26 | SwA | first altitude hold, 23 s in hold between 1.0 and 2.1 m |
| 30 | `flight_30.csv` | 4 | 50 s | 12.52 → 12.28 | SwA | first SD card log (250 Hz, remote channels); reworked altitude hold, 19 s in hold |
| 31 | `flight_31.csv` | 4 | 26 s | 12.37 → 12.33 | SwA | FC on silicone supports; idle only, about 1400 µs, no hover |
| 32 | `flight_32.csv` | 4 | 29 s | 12.34 → 12.18 | SwA | FC on silicone supports, 21 s hover; barometer reads 82 m low from 3 s to the end |
| 33 | `flight_33.csv`, `flight_33_raw_1khz.csv` | 4 | 42 s | 12.28 → 12.08 | SwA | first flight with roll/pitch rate D 0.0005; 31 s airborne, flew ok, no altitude hold; 1 kHz capture is mostly the landing |
| 34 | `flight_34.csv` | 4 | 36 s | 12.15 → 11.98 | SwA | rate D 0.00025 and fixed 62 Hz notch: motor noise less than half of flight 33; motors and ESCs 35–40 °C |
| 35 | `flight_35.csv` | 4 | 64 s | 12.08 → 11.83 | SwA | motor screws with washers and threadlocker (one had fallen out, others loose); good flight, 48 s airborne |
| 36 | `flight_36.csv` | 4 | 101 s | 12.27 → 11.91 | SwA | notch driven by throttle before battery compensation; 23 s altitude hold; lifted on cancelling the hold (stick moved up with the switch); motors about 50 °C, ESCs 40 °C |
| 37 | `flight_37.csv` | 4 | 86 s | 12.01 → 11.68 | SwA | first flight with heading hold (3.5° change in 51 s hands off the yaw stick) and full-stick throttle 1650 µs (hover stick about 1750); barometer drifted down to −13 m |
| 38 | `flight_38.csv` | 4 | 273 s | 11.83 → 11.80 | radio link lost | bench, never above 1208 µs (tachometer timing); baro stepped -66 m at 12 s and stayed |
| 39 | `flight_39.csv` | 4 | 182 s | 11.80 → 11.77 | SwA | bench, never above 1160 µs |
| 40 | `flight_40.csv` | 4 | 76 s | 12.40 → 12.07 | SwA | first flight after redoing the ESC calibration; altitude hold about 48 s |
| 41 | `flight_41.csv` | 4 | 122 s | 12.22 → 11.80 | SwA | first log with every 1 kHz sample of both IMUs (`logs/imu/`), IMU1 flying |
| 42 | `flight_42.csv` | 4 | 109 s | 11.93 → 11.63 | SwA | first flight on both IMUs averaged, with fallback: both used on every sample; much more pitch stick than earlier flights |
| 43 | `flight_43.csv` | 4 | 67 s | 12.42 → 12.23 | SwA | first flight with stick feedforward 0.45, roll/pitch rate P 0.040 and D 0.0005; altitude hold 10 s |
| 44 | `flight_44.csv` | 4 | 96 s | 12.26 → 11.61 | SwA | first flight of the delay predictor (SwD): normal set up to 13.6 s, predictor after that; mild stick moves (to 8.5°), no altitude hold; no oscillation |
| 45 | `flight_45.csv` | 4 | 1 s | none (USB) | SwA | bench arming without battery |
| 46 | `flight_46.csv` | 4 | 58 s | none (USB) | SwA | bench, height help lifted by hand: stick too low, it never engaged |
| 47 | `flight_47.csv` | 4 | 45 s | none (USB) | SwA | bench, height help engaged and released by height; full throttle held the correction at its +60 µs limit, so its direction was not checked |
| 48 | `flight_48.csv` | 4 | 18 s | 12.06 → 11.63 | rotating too fast | predictor always on, height help on SwD (never switched on); rear-left (M3) lost thrust at 17.6 s: crash. Rear-left ESC found burnt and the solder gone at its motor plug; cause mainly a faulty solder joint on a thin wire |
| 49 | `flight_49.csv` | 4 | 6 s | 12.02 → unplugged | radio link lost | arming after the crash, props off: the rear-left ESC burnt, battery voltage fell with the motors commanded off |
| 50 | `flight_50.csv` | 4 | 39 s | 12.50 → 12.40 | SwA | first run after replacing the rear-left ESC, predictor and altitude hold disabled; short throttle-ups |
| 51 | `flight_51.csv` | 4 | 29 s | 12.44 → 12.27 | SwA | flight after the repair, about 23 s airborne up to 1.3 m; motor balance as in flights 42 and 43 |
| 52 | `flight_52.csv` | 4 | 34 s | 12.39 → 12.20 | radio link lost | first flight of the height help (acceleration only), on 6 s: correction within -10..+14 us, the stick moved much more; disarmed by a lost link 2 s after landing |
| 53 | `flight_53.csv` | 4 | 56 s | 12.31 → 12.14 | SwA | height help on twice, 9 s: correction within -8..+9 us, no help felt |
| 54 | `flight_54.csv` | 4 | 50 s | 12.21 → 11.96 | SwA | height help with climb-rate damping, on 19 s, stick still for 15 s: height within 156-187 cm, much better |

## High-rate captures

- `flight_23_ident_250hz.csv`: 5000 samples. identification capture: 5000 samples, 4 ms each, last one is the cut-off
- `flight_24_ident_250hz.csv`: 5000 samples. identification capture: 5000 samples, 4 ms each, last one is the cut-off
- `flight_10_raw_1khz.csv`: 8192 samples. raw capture: 8192 samples, 1 ms each, last one is the cut-off
- `flight_11_raw_1khz.csv`: 8192 samples. raw capture: 8192 samples, 1 ms each, last one is the cut-off

## Other

- `rig/rig_1.csv` … `rig_5.csv`: rig-mode axis logs from before the first flights, taken with the
  mirrored S1-S4 wiring.
- `bench/`: console captures from bench checks (attitude, tilt, lift, radio channels, yaw, SwB scan).
