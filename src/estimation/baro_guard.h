// Guard against impossible steps in the barometer reading, and a record of what the sensor sent
// around one (docs/flight_log.md, "Barometer events"). No hardware here: tests/baroguard.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define BG_JUMP_PA    100.0f   // about 8 m between two readings 31 ms apart; flight noise reaches 3 m
#define BG_KEEP       4u       // readings kept from before a step, and as many from the step on
#define BG_MAX_EVENTS 4u       // recorded per arming
#define BG_WAIT_MS    500u     // no more readings, or no registers: record what there is

typedef struct {
    uint8_t raw[6];            // data registers 0x00..0x05: pressure, temperature
    uint8_t rdy;               // MEAS_CFG as read before them
    float   pa, temp_c;
} baro_reading_t;

typedef struct {
    uint8_t  raw[2 * BG_KEEP][6];
    uint8_t  rdy[2 * BG_KEEP];
    float    pa[2 * BG_KEEP];
    float    temp_c[2];        // last reading before the step, first one of it
    uint8_t  cfg[4];           // registers 0x06..0x09, read back afterwards
    uint32_t i2c_ok, i2c_err;
    uint8_t  n;                // readings filled; the first BG_KEEP are from before the step
    uint8_t  cfg_ok;
    uint8_t  pad[2];
} baro_event_t;
_Static_assert(sizeof(baro_event_t) == 112, "one SD log record");

typedef struct {
    baro_reading_t last[BG_KEEP];
    uint32_t seen;
    float    good_pa;          // the last reading that was accepted
    bool     was_armed;
    unsigned events;           // since arming
    enum { BG_IDLE, BG_COLLECT, BG_NEED_CFG, BG_WAIT_CFG, BG_DONE } state;
    uint32_t since;            // millis() of the last state change
    uint32_t step_ms;          // when the step of `ev` was seen
    bool     step_armed;
    baro_event_t ev;
} baro_guard_t;

// Every new reading. False: armed and more than BG_JUMP_PA from the last accepted one, do not use it.
bool baroguard_sample(baro_guard_t *g, const baro_reading_t *r, bool armed, uint32_t now_ms);
// True once per event: read registers 0x06..0x09 and hand them to baroguard_cfg.
bool baroguard_want_cfg(baro_guard_t *g);
void baroguard_cfg(baro_guard_t *g, const uint8_t cfg[4], bool ok);
// True once, when an event is complete. step_ms and step_armed tell when it happened.
bool baroguard_event(baro_guard_t *g, uint32_t now_ms, uint32_t i2c_ok, uint32_t i2c_err, baro_event_t *out);
