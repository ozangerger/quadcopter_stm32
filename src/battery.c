#include "battery.h"

#define SAMPLE_S  0.02f
#define FILTER_S  0.5f

static float        filtered;
static batt_state_t state = BATT_ABSENT;
static bool         pending;
static uint32_t     pending_since;

static batt_state_t level_of(float v)
{
    return v < BATT_CRITICAL_V ? BATT_CRITICAL : v < BATT_LOW_V ? BATT_LOW : BATT_OK;
}

void battery_feed(float volts, uint32_t now_ms, bool armed)
{
    if (volts < BATT_PRESENT_V) {
        filtered = 0;
        state = BATT_ABSENT;
        pending = false;
        return;
    }
    if (state == BATT_ABSENT) {         // just plugged in: no slow ramp from zero
        filtered = volts;
        state = BATT_OK;
    }
    filtered += (volts - filtered) * (SAMPLE_S / (SAMPLE_S + FILTER_S));

    batt_state_t level = level_of(filtered);
    if (level > state) {                // getting worse: has to last
        if (!pending) { pending = true; pending_since = now_ms; }
        if (now_ms - pending_since >= BATT_HOLD_MS) { state = level; pending = false; }
        return;
    }
    pending = false;
    // Voltage recovers when the load drops, so warnings stay until disarmed.
    if (level < state && !armed && level_of(filtered - BATT_RECOVER_V) < state)
        state = level_of(filtered - BATT_RECOVER_V);
}

float battery_volts(void)          { return filtered; }
batt_state_t battery_state(void)   { return state; }

const char *battery_state_str(batt_state_t s)
{
    static const char *const names[] = { "no battery", "OK", "LOW", "CRITICAL" };
    return names[s];
}

const char *battery_arm_blocker(bool usb_connected)
{
    if (state == BATT_ABSENT) return usb_connected ? 0 : "no battery voltage reading";
    if (filtered < BATT_LOW_V) return "battery below 10.5 V";
    return 0;
}
