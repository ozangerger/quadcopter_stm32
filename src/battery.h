// Battery state from the measured voltage (3S LiPo, docs/control.md "Safety").
// It only reports and blocks arming: it never disarms or cuts throttle.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define BATT_PRESENT_V   5.0f       // below this: no battery on the VBAT pad
#define BATT_LOW_V       10.5f      // 3.5 V per cell: warn, refuse to arm
#define BATT_CRITICAL_V  9.9f       // 3.3 V per cell: land now
#define BATT_RECOVER_V   0.2f       // above the limit by this to clear (disarmed)
#define BATT_HOLD_MS     2000u      // below a limit this long before warning

typedef enum { BATT_ABSENT, BATT_OK, BATT_LOW, BATT_CRITICAL } batt_state_t;

void battery_feed(float volts, uint32_t now_ms, bool armed);    // at 50 Hz
float battery_volts(void);                                       // filtered, 0 if absent
batt_state_t battery_state(void);
const char *battery_state_str(batt_state_t s);
// Why the battery forbids arming, or NULL. With no battery reading, only a
// bench with a USB console may arm.
const char *battery_arm_blocker(bool usb_connected);
