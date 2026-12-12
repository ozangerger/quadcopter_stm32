# Motor test: output order and spin direction

Finds which output (S1–S4) drives which motor, and which way each motor spins.
Needs the battery. **Props off.**

## Target layout (X, seen from above, arrow forward)

```
           front
   M4 (CW)       M1 (CCW)
        \         /
         [ FC ↑ ]
        /         \
   M3 (CCW)      M2 (CW)
```

| Motor | Position    | Spin (from above) |
|-------|-------------|-------------------|
| M1    | front-right | CCW               |
| M2    | rear-right  | CW                |
| M3    | rear-left   | CCW               |
| M4    | front-left  | CW                |

The S-to-M order does not have to match: the firmware gets a table. Spin
direction **must** match: reverse a motor by swapping **any two** of its three
wires to the ESC (battery unplugged).

## Procedure

1. **Props off.** Put a small piece of tape on each motor bell so the direction
   is easy to see.
2. USB connected. Open the console:
   `python3 -m serial.tools.miniterm /dev/ttyACM0 115200`
3. With the battery still unplugged, type `MOTORS!`. Outputs go to 1000 µs.
4. Plug in the battery. The ESCs play the startup tune ("diriri"), then a long
   beep: they see the signal and have armed.
5. Press `1`. S1 is driven for 3 s at 1100 µs, then stops.
   If nothing turns, press `+` a few times (10 µs each, max 1300) and press `1`
   again. SimonK ESCs that were never calibrated may need ~1150 µs to start.
6. Note which motor turned and its direction seen from above.
7. Repeat with `2`, `3`, `4`.
8. Press `q` (leave the test, outputs back to 1000 µs), then unplug the battery.

Other keys: `0` resets to 1100 µs, `w` checks the output pins, `f` toggles
the 400/50 Hz frame. Any key other than these, `1`–`4` and `+`/`-` stops the motors at once. Unplugging
USB also switches the outputs off. Unplugging the battery always stops
everything.

## Results

| Output | Motor position | Spin (from above) | Start throttle (µs) |
|--------|----------------|-------------------|---------------------|
| S1     | M1 front-right | CCW (correct)     | ≤1200 |
| S2     | M2 rear-right  | CW (correct)      | ≤1200 |
| S3     | M3 rear-left   | CCW (correct)     | ≤1200 |
| S4     | M4 front-left  | CW (correct)      | ≤1200 |

**Correction, 2026-12-12 (later):** the table above was wrong. With the ESCs wired
as first tested, S1–S4 spun M4, M3, M2, M1 in that order: the roll and yaw signs
were reversed on the first tethered lifts (the quad spun CCW at up to 250°/s as
the controller raised the wrong motors). Fixed in wiring: the signal leads of
S1↔S4 and S2↔S3 were swapped, so S1–S4 now drive M1–M4 in order. After that the
yaw runaway was gone. Lesson: check which *physical* motor each output drives,
not only what the controller commands.

All four directions confirmed on 2026-12-12. Motor speeds felt a bit uneven at
1200 µs, before ESC calibration. After calibration they looked similar, with
small differences. M2 (rear-right) stuttered a little at start: retested with six
starts, one very short stutter on the first only. Watch it, no action needed.
