// DPS310 barometer on I2C2 (0x76), non-blocking: call baro_poll() every loop pass.
#pragma once
#include <stdbool.h>

bool baro_init(void);            // false: not found or not configured
bool baro_ok(void);
// Returns true when a new pressure sample arrived: *pa in pascal, *temp_c in degrees C.
bool baro_poll(float *pa, float *temp_c);
// Height above the pressure at `p0` pascal, metres (up positive).
float baro_height_m(float pa, float p0);

// Debug counters (console key u).
typedef struct { unsigned ok, err; unsigned char raw[9]; } baro_dbg_t;
extern baro_dbg_t baro_dbg;
