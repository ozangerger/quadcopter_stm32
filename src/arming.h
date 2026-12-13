// Arming and open-loop throttle from the transmitter (bench stage: PROPS OFF).
//   SwA (CH5): up = disarmed, down = armed. CH3 = throttle.
// Armed with the stick up, the stabiliser (controller.h) sets each motor, inside
// bench limits. The stick at the bottom stops them whatever it asks.
// Arming needs the switch moved from up to down with the link OK, the throttle
// low and nothing blocking. Switch up or link loss disarms at once; arming
// again needs the switch to go up first.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "controller.h"
#include "drivers/ibus.h"

#define ARM_THR_LOW_MAX_US  1050u   // stick at or below this: motors stopped
#define ARM_RUN_MIN_US      ((uint16_t)(1000.0f + CTRL_IDLE * 1000.0f + 0.5f))  // lowest running output
#define ARM_THR_MAX_US      1650u   // average output at full stick, reference at 11.1 V (battery compensation scales it)
#define ARM_THR_KNEE_F      0.55f   // stick position (0..1 above the dead zone) of the throttle knee
#define ARM_THR_KNEE_US     1460.0f // average output at the knee; hover is about 1550 at the 11.1 V reference
#define ARM_MOTOR_MAX_US    1700u   // no single motor above this
_Static_assert(ARM_MOTOR_MAX_US == 1000 + (int)(CTRL_MOTOR_MAX * 1000.0f + 0.5f),
               "ARM_MOTOR_MAX_US must match CTRL_MOTOR_MAX in controller.h");
#define ARM_TILT_MAX_DEG    45.0f   // tilted further than this ...
#define ARM_TILT_MS         100u    // ... for this long: disarm
#define ARM_RATE_MAX_DPS    250.0f  // rolling or pitching faster: disarm (bench limit)

// Tilt cut-off; the default is ARM_TILT_MAX_DEG for ARM_TILT_MS.
void arming_set_tilt_limit(float deg, uint32_t ms);
// Call every millisecond. `blocker` is why the board may not arm now, or NULL.
// `tilt_deg` is the angle of the frame away from level.
void arming_update(const ibus_state_t *rc, uint32_t now_ms, const char *blocker, float tilt_deg);
void arming_disarm(const char *why);
// Why the last armed run ended (for the flight log); a string literal.
const char *arming_last_disarm(void);
bool arming_armed(void);
// Throttle for the mixer: 0 (disarmed or stick low) up to the bench limit,
// on the mixer's scale where 1.0 is full power.
float arming_throttle(void);
// Motor pulses from the mixer's M1..M4 (0..1). All 1000 us unless armed with
// the stick up.
void arming_motor_us(const float motor[4], uint16_t us[4]);
