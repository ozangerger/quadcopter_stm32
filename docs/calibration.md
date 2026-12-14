# Calibration routines

Three calibrations, each started a different way:

| Routine            | Trigger                       | Stored in | How often                         |
|--------------------|-------------------------------|-----------|-----------------------------------|
| ESC throttle range | USB console `esccal`          | ESC EEPROM | once per ESC set / ESC swap      |
| Gyro bias          | automatic at boot + radio SwC | RAM       | every boot, re-run any time       |
| Accel level trim   | radio SwC (down)              | MCU flash | after building / changing the frame |

Common rules for all of them:

- Only when **disarmed**. Arming is blocked while any calibration runs and until
  the boot gyro calibration has finished.
- Motor outputs are 1000 µs (or off) in every calibration state except the ESC
  full-throttle step.
- Progress and results are printed on the USB console when connected. LED
  patterns give the same feedback without a laptop.

---

## 1. ESC throttle-range calibration (USB)

Teaches all four SimonK ESCs the same 1000–2000 µs range. SimonK learns the top
of the range when it powers up and sees full throttle, and the bottom when the
throttle then drops to minimum.

The FC and ESCs share the battery, so the FC must be running from USB **before**
the battery is plugged in. Then it can show full throttle at the moment the ESCs
power up.

### Procedure

1. **Props off.** Battery unplugged. USB connected, serial terminal open.
2. Type `esccal`. The FC checks:
   - disarmed;
   - VBAT < 3 V (battery not connected, ESCs unpowered).

   If a check fails, it prints the reason and refuses.
3. The FC asks `Props removed? type yes:`. Anything other than `yes` cancels.
4. The FC sends **2000 µs** on S1–S4 and prints `Connect battery now`.
   LED: fast blue blink.
5. You plug in the battery. The FC sees VBAT rise above 9 V and prints
   `Battery detected. Press Enter after the ESCs finish beeping`.
6. You press Enter when the "full throttle learned" beeps end.
7. The FC sends **1000 µs**. The ESCs beep again and save the range. The FC
   prints `Done. Unplug battery`. From here the output stays locked at 1000 µs.
8. You unplug the battery. The FC sees VBAT fall below 3 V, leaves calibration
   mode and returns to normal disarmed state.

### Abort and timeouts

| Event                                   | Action                                     |
|-----------------------------------------|--------------------------------------------|
| Any key while waiting for the battery   | 1000 µs at once, leave mode                |
| Any key other than Enter after battery  | 1000 µs at once                            |
| USB disconnected                        | 1000 µs at once                            |
| No battery within 30 s of step 4        | 1000 µs, leave mode                        |
| No Enter within 30 s of step 5          | 1000 µs (ESCs learn the low end anyway)    |

If the battery is connected when an abort happens, the output stays locked at
1000 µs until the battery is unplugged, as in step 8.

An abort can at worst leave an ESC with a half-learned range. Running `esccal`
again fixes it.

### State machine

```
IDLE ──esccal + checks + "yes"──> WAIT_BATTERY (2000 µs)
WAIT_BATTERY ──VBAT > 9 V──> WAIT_BEEPS (2000 µs)
WAIT_BEEPS ──Enter──> DONE (1000 µs, locked)
DONE ──VBAT < 3 V──> IDLE
any state ──abort / USB lost / timeout──> 1000 µs ──> IDLE (via DONE if battery present)
```

### Without calibrating

SimonK's default range is about 1060–1860 µs. If calibration is skipped, the
firmware maps throttle to that range instead.

---

## 2. Gyro bias estimation

A gyro reads a small non-zero rate at rest (ICM42688-P: typically within
±0.5 °/s). The bias drifts with temperature, so it is measured fresh at every
boot and kept in RAM only.

### When it runs

- **Automatically after boot**, once the IMU is up. Arming is blocked until it
  succeeds.
- **On demand** with radio switch SwC in the middle position (see section 4),
  e.g. after the board has warmed up.

### Method

1. Collect 2 s of gyro and accel samples from both IMUs at the loop rate.
2. Check the board was still:
   - each gyro axis: standard deviation < 0.5 °/s, peak-to-peak < 3 °/s;
   - accel magnitude stays within 1 g ± 0.05 g.
3. If still: bias = mean of each gyro axis. Sanity limit |bias| < 5 °/s per axis.
   Above that, report a sensor fault.
4. If it moved: discard the samples and start again (boot) or report failure
   (on demand). At boot, if one IMU has its bias and the other still fails after
   two more tries, the other is given up and flight goes on with one (control.md).

The board does not need to be level for this, only still. Props do not need to
be removed (motors are not running), but the battery may be in or out.

---

## 3. Accel level trim

Measures how far the board sits from level in the frame. Without it, angle-mode
"level" would be tilted by the board's mounting error and the quad would drift.

### Method

1. Place the quad on a level surface, still.
2. Trigger with SwC down (see section 4).
3. Run the gyro bias routine first (same 2 s window, same stillness checks).
4. Average accel over the window and compute roll and pitch trim angles from the
   gravity vector, for each IMU (IMU2 turned into IMU1's axes). The trim is the
   mean of the two, or the one that worked.
5. Reject if the trim is over 10° (not on a level surface, or the board is
   mounted wrong). Reject if the accel magnitude is off by more than 0.05 g.
6. Save roll/pitch trim to MCU flash (config sector, with a CRC).

This is a level trim, not a full accel calibration. A 6-position accel
calibration (bias and scale per axis) can be added later as a USB console
command if angle estimates turn out poor.

---

## 4. Radio switch trigger (FS-i6X)

One 3-position switch, **SwC on CH6**, selects the calibration:

| SwC position | Action                       |
|--------------|------------------------------|
| up           | normal (no calibration)      |
| middle       | gyro bias                    |
| down         | gyro bias + accel level trim |

SwA on CH5 is kept free for the arm switch (later).

### Trigger rules

- Acts on a **change** of position, never on the position the switch is in at
  power-up. If SwC is not up at boot, it must go to up first before it can
  trigger anything.
- The position must be held for **0.5 s** before acting. Moving up → down passes
  through middle quickly, and the hold time stops that from starting a gyro-only
  run.
- Accepted only when:
  - disarmed;
  - throttle stick low (CH3 < 1050);
  - valid iBUS link.
- After a run (success or failure), SwC must return to up before the next
  trigger.

### Feedback

Implemented so far: the blue LED blinks at 4 Hz while a calibration runs
(1 Hz normally, 10 Hz if an IMU failed). Results and failures are printed on
the USB console as `[cal] ...` lines. Distinct success/failure LED patterns and
the buzzer (PA15) are still to do.

### FS-i6X setup

1. *System → RX setup → Output mode*: **i-BUS** (and PPM off).
2. *Functions setup → Aux. channels*: assign CH5 to CH10 as in the table below.
3. *Functions setup → Failsafe*: set the values in the table below, so a lost
   link never shows as throttle-up.

| Channel | Control                | Function                 | Failsafe                        |
|---------|------------------------|--------------------------|---------------------------------|
| CH1     | right stick left/right | roll                     | centre, 1500 µs                 |
| CH2     | right stick up/down    | pitch                    | centre, 1500 µs                 |
| CH3     | left stick up/down     | throttle                 | **≈ 880 µs**, below any stick   |
| CH4     | left stick left/right  | yaw                      | centre, 1500 µs                 |
| CH5     | SwA (2-position)       | arm                      | off (switch up), 1000 µs        |
| CH6     | SwC (3-position)       | calibration              | not needed                      |
| CH7     | SwB (2-position)       | altitude hold (disabled) | off (switch up), 1000 µs        |
| CH8     | SwD (2-position)       | height help              | not needed                      |
| CH9     | VrA (knob)             | not used                 | not needed                      |
| CH10    | VrB (knob)             | not used                 | not needed                      |

"Not needed": the firmware ignores every channel while the link is lost. That covers
CH7 too; its failsafe is a second safeguard, so altitude hold reads off in failsafe.

To get CH3 below the stick's range:

1. *Functions setup → End points*: CH3 low end to 120%.
2. Throttle stick fully down.
3. *Functions setup → Failsafe → CH3*: On, save.
4. Set the CH3 end point back to 100%.

Save the CH1, CH2 and CH4 failsafe with the sticks centred, CH5 with SwA up and
CH7 with SwB up.

Check after any change to the transmitter's settings: switch the transmitter off.
Within about 3 s the console (key `c`) must show the throttle below 950 µs and
the link as lost.

---

## Implementation status (2026-12-12)

Code: `src/estimation/gyro_cal.c` (window statistics), `src/cal_manager.c`
(boot run, SwC trigger, bias and trim storage).

| Item                         | Status                                         |
|------------------------------|------------------------------------------------|
| ESC calibration (`ESCCAL!`)  | done on all four, 2026-12-12; now refused while a battery is detected |
| Boot gyro calibration        | done: both IMUs, retries until still           |
| SwC middle: gyro             | done, tested                                   |
| SwC down: gyro + level trim  | done, tested; trim is applied to roll/pitch    |
| Level trim saved to flash    | **not yet**: RAM only, lost at power-off       |
| Arming blocked until calibrated | done (boot gyro calibration, `src/arming.c`) |

Bench test: SwC middle and down both trigger after a 0.5 s hold; IMU biases
repeat to within 0.003 °/s between runs; level trim measured roll +1.10°,
pitch +0.42° on the desk, after which roll/pitch read 0.00. Yaw drift after a
warm recalibration ≈ 0.001 °/s.
