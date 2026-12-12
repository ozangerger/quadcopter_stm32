// Battery voltage sense: PC0 (ADC1 channel 10) behind a divider, see board.h.
// Polled, never blocks after init.
#pragma once
#include <stdbool.h>

void vbat_init(void);
// True when a new conversion is ready: *volts is the battery voltage. Starts the
// next one. Call every 20 ms or slower.
bool vbat_poll(float *volts);
