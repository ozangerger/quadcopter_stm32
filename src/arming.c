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
static uint16_t output = MOTOR_MIN_US;

static uint16_t throttle_to_us(uint16_t stick)
{
    if (stick <= ARM_THR_LOW_MAX_US) return MOTOR_MIN_US;
    if (stick > STICK_MAX_US) stick = STICK_MAX_US;
    return (uint16_t)(ARM_RUN_MIN_US + (uint32_t)(stick - ARM_THR_LOW_MAX_US)
                      * (ARM_RUN_MAX_US - ARM_RUN_MIN_US) / (STICK_MAX_US - ARM_THR_LOW_MAX_US));
}

void arming_disarm(const char *why)
{
    output = MOTOR_MIN_US;
    sw_was_up = false;
    if (!armed) return;
    armed = false;
    console_printf("DISARMED (%s)\r\n", why);
}

void arming_update(const ibus_state_t *rc, uint32_t now_ms, const char *blocker)
{
    if (!ibus_link_ok(rc, now_ms)) { arming_disarm("radio link lost"); return; }

    uint16_t sw = rc->ch[ARM_CH], stick = rc->ch[THR_CH];
    if (armed) {
        if (sw < SW_DOWN_MIN_US) {
            arming_disarm("SwA");
            sw_was_up = sw <= SW_UP_MAX_US;
            return;
        }
        output = throttle_to_us(stick);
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
        output = MOTOR_MIN_US;
        console_printf("ARMED: throttle stick drives all four motors, SwA up stops them\r\n");
    }
}

bool arming_armed(void)         { return armed; }
uint16_t arming_output_us(void) { return output; }
