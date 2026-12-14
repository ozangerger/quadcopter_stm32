# Design plan: position hold and safety

Agreed 2026-12-14 in a design review. **Nothing here is implemented yet.** What
flies today is described in [control.md](control.md).

## Goal

Bring a quadcopter to life with its own firmware, without ArduPilot, and add
capabilities to it one at a time, each backed by measurements.

Next capability: **hold position and height**, well enough to fly indoors.

## Targets

Not simulated and not measured. They are what a test is judged against.

| Quantity | Target |
|---|---|
| Position (xy), hands off for 30 s | within 0.5 m |
| Height, hands off for 30 s | within ±10 cm |
| Speed the sticks command in auto mode | at most 0.5 m/s |

Zero drift is not a target: optical flow measures speed, not position, so a hold
built on it creeps.

## Flying envelope

Line of sight, under about 3 m, nobody near. Outdoors over grass. Indoors only
after the [indoor gate](#indoor-gate).

## Rules in the air

1. SwA always stops the motors at once, as long as the radio link works.
2. Automatic actions keep the quad flying or descending. They stop the motors
   only when it has clearly crashed or is out of control.
3. Bad sensor data during a hold: back to manual angle mode, the correction
   fading out, and a warning on the transmitter.

## Decisions

### Automatic mode

- One master switch allows it. It replaces the altitude hold and height help
  switches.
- With the switch on, the quad holds after 1 s without input.
- Roll or pitch input releases only the xy hold (see [Open](#open)).
- The throttle stick stays where it is put, so "no input" means it has not moved.
  Moving it commands climb or sink, measured from where it was when the hold
  engaged, as the existing altitude hold does.
- Raw stick thrust comes back only with the master switch off, blended over 3 s.
- Take off by hand. The hold engages above 0.8 m.
- Once the range sensor works: land by holding the throttle down until touchdown
  stops the motors. Until then, switch the master switch off and land by hand.
  This needs the existing hold's 0.75 m lowest target and 0.45 m release removed.

### Safety changes

| Change | Why |
|---|---|
| Limit roll and pitch setpoints together to 30° of total tilt | A full diagonal stick asks for 41.4° today, 3.6° under the 45° cut |
| Freeze the integrators past 20° of tilt or below 1390 µs, instead of zeroing them | Centre-of-gravity and yaw trim vanish mid-manoeuvre today |
| Rate cut: only when every healthy IMU reads over 250 °/s for 20 ms | Today one 1 ms sample of the averaged gyro stops the motors |
| Refuse to arm until the link has been good, lost and good again since power-up | Shows that the receiver failsafe is set ([hardware.md](hardware.md)) |
| Arming host tests, written before any of the above | There are none in `tests/` |

The tilt cut stays at 45° for 0.1 s.

Notes for the rate cut:

- It needs a rate from each IMU. The controller only has the average.
- A faulty IMU stays in the average for up to 200 ms before it is dropped.
- The flight 48 log cannot show whether the 20 ms rule would have fired, because
  logging stopped at the cut. The tilt cut remains as a backup.

### Automatic descents

| Trigger | Behaviour |
|---|---|
| Radio link lost in flight | Descend at 0.5 m/s, holding xy if the flow sensor is healthy and level if not; stop on touchdown. No remote stop during it. |
| Battery at 9.9 V for 2 s (after height hold is proven) | The same descent, but the pilot can still steer. Warning on the transmitter from 10.5 V. |
| Throttle at the bottom in the air (after ranging works) | Fast controlled descent; motors stop only on the ground or with SwA. |

- **Snag:** in the link-loss descent nobody commands tilt, so tilt past 30° stops
  the motors. The 30° is an estimate, to be checked on logged descents.
- Added while writing this up, not discussed:
  - The 30° cut starts only once the quad has levelled, so a link lost during a
    hard manoeuvre does not stop the motors.
  - It does not apply to the steerable low-battery descent, where full stick is
    30°. The 45° cut applies there.
  - Once the bottom stick means "descend", it can no longer zero the integrators
    in the air. Zero them on touchdown or disarm instead.
- There is no obstacle awareness. A single downward range reading does not see an
  edge. The cleared room is the protection for now.

The link-loss draft ([link_loss_plan.md](link_loss_plan.md)) has four faults to
fix first:

1. Taking back control needs the stick at only 1420 µs, about 120 µs under hover.
2. SwA flicked up during a short dropout is ignored afterwards.
3. Without the barometer, a high recent stick makes it climb, then cut.
4. The 30 s time limit stops the motors in the air from above about 14 m.

### Known limit

A crash of the firmware or a watchdog reset in flight means a fall. There is no
in-flight recovery.

## Hardware

| Item | Use | Wiring |
|---|---|---|
| MicoAir MTF-01 (optical flow and range) | xy and height | A spare UART, TX2/RX2 proposed |
| VL53L7CX (8×8 distance zones) | Later: check that the ground below is flat. It is not a flow sensor | I2C |
| Receiver SENS port | Battery voltage to the transmitter; the firmware acts as the sensor | TX7 pad, one wire |
| Prop guards | Indoors | |

Before connecting the SENS wire, measure the receiver's signal level.

The delay predictor stays off.

## Order of work

One change per test flight. Steps 1–5 need no new sensor.

1. Arming host tests.
2. Tilt limit, integrator freeze, new rate cut, failsafe check before arming.
3. Altitude hold back on, alone, outdoors. Check ESC temperatures after the first
   short flight.
4. Battery voltage on the transmitter: bench test with an alarm at 10.5 V.
5. Link-loss descent, level only, with the four faults fixed.
6. MTF-01: logging only, then height, then xy hold.
7. Automatic mode with the master switch, then the low-battery and bottom-stick
   descents.
8. README with video, once the hover is stable. Then the indoor gate.
9. Later: VL53L7CX ground check.

## Indoor gate

All of:

- Five outdoor flights in a row that meet the targets, with no unexpected disarm
  and normal ESC temperatures.
- Link loss and sensor loss tested tethered.
- Prop guards fitted, a cleared room of at least 4 × 4 m, nobody else inside, a
  lit and textured floor.

The cause of the rear-left ESC failure (flight 48) and of the transmitter
switching itself off are still unknown. These flights are also their test.

## Open

- **Roll and pitch in auto mode:** back to manual angle mode (as written above),
  or a speed command up to 0.5 m/s? The speed target assumes the second.
- Link back during a descent: hand control back, or always land?
- Link lost with no height estimate: descend blind (the draft touched down at up
  to 2.2 m/s in simulation) or stop?
- How to tell "in flight" for link loss before the range sensor works.
- How long the receiver repeats the last sticks before its failsafe (up to about
  3 s seen).
- Whether the FS-i6X can sound an alarm on the voltage sent to it.
- All-up weight and thrust margin with guards and sensors added.
