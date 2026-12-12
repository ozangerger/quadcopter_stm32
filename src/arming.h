// Arming and open-loop throttle from the transmitter (bench stage: PROPS OFF).
//   SwA (CH5): up = disarmed, down = armed. CH3 = throttle.
// Arming needs the switch moved from up to down with the link OK, the throttle
// low and nothing blocking. Switch up or link loss disarms at once; arming
// again needs the switch to go up first.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "drivers/ibus.h"

#define ARM_THR_LOW_MAX_US  1050u   // stick at or below this: motors stopped
#define ARM_RUN_MIN_US      1100u   // output just above the bottom of the stick
#define ARM_RUN_MAX_US      1400u   // output at full stick (bench limit)

// Call every millisecond. `blocker` is why the board may not arm now, or NULL.
void arming_update(const ibus_state_t *rc, uint32_t now_ms, const char *blocker);
void arming_disarm(const char *why);
bool arming_armed(void);
uint16_t arming_output_us(void);    // for all four motors; 1000 when disarmed
