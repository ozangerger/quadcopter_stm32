#include "arming.h"
#include "console.h"
#include "drivers/motors.h"

#define ARM_CH         4        // CH5, SwA
#define THR_CH         2        // CH3
#define SW_UP_MAX_US   1250u
#define SW_DOWN_MIN_US 1750u
#define STICK_MAX_US   2000u

static bool     armed;
static bool     sw_was_up;      // switch seen up since the last arm attempt
static float    throttle;       // 0 = stick low
static bool     running;        // armed and stick up
static bool     tilted;
static uint32_t tilted_since;
static float    tilt_max = ARM_TILT_MAX_DEG;
static uint32_t tilt_ms  = ARM_TILT_MS;

void arming_set_tilt_limit(float deg, uint32_t ms) { tilt_max = deg; tilt_ms = ms; }

static float stick_to_throttle(uint16_t stick)
{
    if (stick <= ARM_THR_LOW_MAX_US) return 0;
    if (stick > STICK_MAX_US) stick = STICK_MAX_US;
    float f = (float)(stick - ARM_THR_LOW_MAX_US) / (STICK_MAX_US - ARM_THR_LOW_MAX_US);
    // Two slopes: steep up to the knee (the quad is still on the ground there), then
    // a gentle slope to the tether limit, so a hover correction is a small thrust change.
    float us = f <= ARM_THR_KNEE_F
        ? ARM_RUN_MIN_US + (ARM_THR_KNEE_US - ARM_RUN_MIN_US) * (f / ARM_THR_KNEE_F)
        : ARM_THR_KNEE_US + (ARM_THR_MAX_US - ARM_THR_KNEE_US) * ((f - ARM_THR_KNEE_F) / (1.0f - ARM_THR_KNEE_F));
    return (us - ARM_RUN_MIN_US) / (float)(MOTOR_MAX_US - ARM_RUN_MIN_US);
}

static const char *last_why = "not armed since boot";   // callers pass string literals

const char *arming_last_disarm(void) { return last_why; }

void arming_disarm(const char *why)
{
    throttle = 0;
    running = tilted = false;
    sw_was_up = false;
    if (!armed) return;
    armed = false;
    last_why = why;
    console_printf("DISARMED (%s)\r\n", why);
}

void arming_update(const ibus_state_t *rc, uint32_t now_ms, const char *blocker, float tilt_deg)
{
    if (!ibus_link_ok(rc, now_ms)) { arming_disarm("radio link lost"); return; }

    uint16_t sw = rc->ch[ARM_CH], stick = rc->ch[THR_CH];
    if (armed) {
        if (sw < SW_DOWN_MIN_US) {
            arming_disarm("SwA");
            sw_was_up = sw <= SW_UP_MAX_US;
            return;
        }
        if (tilt_deg <= tilt_max) {
            tilted = false;
        } else if (!tilted) {
            tilted = true;
            tilted_since = now_ms;
        } else if (now_ms - tilted_since >= tilt_ms) {
            arming_disarm("tilted too far");
            return;
        }
        running = stick > ARM_THR_LOW_MAX_US;
        throttle = stick_to_throttle(stick);
        return;
    }

    if (sw <= SW_UP_MAX_US) { sw_was_up = true; return; }
    if (sw < SW_DOWN_MIN_US || !sw_was_up) return;

    sw_was_up = false;          // one attempt per flick of the switch
    if (blocker) {
        console_printf("arm refused: %s (SwA up, then down to retry)\r\n", blocker);
    } else if (stick > ARM_THR_LOW_MAX_US) {
        console_printf("arm refused: throttle not low (SwA up, then down to retry)\r\n");
    } else {
        armed = true;
        throttle = 0;
        running = tilted = false;
        console_printf("ARMED: stabiliser drives the motors above idle throttle, SwA up stops them\r\n");
    }
}

bool  arming_armed(void)    { return armed; }
float arming_throttle(void) { return throttle; }

void arming_motor_us(const float motor[4], uint16_t us[4])
{
    for (int m = 0; m < 4; m++) {
        if (!armed || !running) { us[m] = MOTOR_MIN_US; continue; }
        float v = MOTOR_MIN_US + motor[m] * (MOTOR_MAX_US - MOTOR_MIN_US);
        if (!(v > ARM_RUN_MIN_US)) v = ARM_RUN_MIN_US;       // also catches NaN
        if (v > ARM_MOTOR_MAX_US) v = ARM_MOTOR_MAX_US;
        us[m] = (uint16_t)(v + 0.5f);
    }
}
