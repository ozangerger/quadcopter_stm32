// Automatic flight log on the microSD card (docs/flight_log.md, "SD card log").
//
// Disarmed: a file LOGnnnn.BIN is pre-allocated contiguous, so that in flight only raw sectors
// are written and the FAT is left alone. Armed: 128-byte records go into a RAM ring and from
// there to the card by DMA; nothing here waits for the card. Disarmed again: the file is cut to
// its real length and the next one is prepared. Every arm makes one file.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "flightlog.h"
#include "estimation/baro_guard.h"

#define SDLOG_DIV           4u            // one record per 4 control steps: 250 Hz
#define SDLOG_FILE_BYTES    (64u << 20)   // pre-allocated per flight: 33 minutes
#define SDLOG_CLOSE_MS      1000u         // disarmed this long before the file is closed

// File format, read by scripts/sdlog2csv.py.
#define SDLOG_REC_BYTES     256u
#define SDLOG_MAGIC         0x51A7u
#define SDLOG_VERSION       3u             // 2: rc, link, yaw. 3: 256-byte records, every sample of both IMUs
enum { SDLOG_HEADER = 1, SDLOG_DATA = 2, SDLOG_END = 3, SDLOG_BARO = 4 };

typedef struct {
    uint32_t period_ms;                   // nominal time between data records
    float    kp[3], ki[3], kd[3], angle_p;
    float    trim_roll, trim_pitch;       // deg, level trim in use
    float    gyro_bias[2][3];             // dps, body axes, of IMU1 and IMU2
} sdlog_info_t;

// What the SD log records on top of the RAM log's fields.
#define SDLOG_RC_CH 10u
typedef struct {
    uint16_t rc[SDLOG_RC_CH];             // us, receiver channels 1..10 as received (held if the link drops)
    uint16_t link;                        // 1: radio link up
    int16_t  yaw;                         // 0.1 deg from the estimate; no magnetometer, so it drifts
} sdlog_extra_t;

// One sample of one IMU: chip LSB turned into body axes (FRD), gyro 1/16.4 dps, accel 1/2048 g.
// Nothing removed or filtered.
typedef struct { int16_t g[3], a[3]; } sdlog_imu_t;

// Both IMUs as read on one 1 ms tick.
typedef struct {
    sdlog_imu_t imu[2];
    uint16_t    t_us[2];                  // micros() & 0xFFFF when each was read
    uint8_t     flags;                    // bit 0, 1: IMU1, IMU2 read; 2, 3: new sample; 4, 5: used
    int16_t     temp[2];                  // 0.01 C
} sdlog_tick_t;

// The ticks of one record, as stored.
typedef struct {
    sdlog_imu_t imu[SDLOG_DIV][2];
    uint16_t    t_us[SDLOG_DIV][2];
    uint8_t     flags[SDLOG_DIV];
    int16_t     temp[2];                  // of the last tick
} sdlog_ticks_t;

typedef struct {
    uint16_t magic;
    uint8_t  type, version;
    uint32_t session;                     // same in all records of one file
    uint32_t seq;                         // counts up; a gap means records were dropped
    uint32_t ms;                          // since arming
    union {
        struct {
            fl_sample_t s;                // the fields of the RAM flight log
            int16_t gyro[3];              // 0.1 deg/s, mean of SDLOG_DIV samples, bias removed, unfiltered
            int16_t acc[3];               // mg, mean of SDLOG_DIV samples
            sdlog_extra_t x;
            sdlog_ticks_t ticks;
        } data;
        sdlog_info_t info;
        baro_event_t baro;
        struct { char why[48]; uint32_t dropped; } end;
        uint8_t raw[SDLOG_REC_BYTES - 16];
    };
} sdlog_rec_t;
_Static_assert(sizeof(sdlog_rec_t) == SDLOG_REC_BYTES, "record size");

// Disarmed only, blocks for up to about a second: mounts the card, closes a file still open,
// prepares the next one and checks the DMA write path on it.
void sdlog_prepare(void);
void sdlog_start(const sdlog_info_t *info, uint32_t now_ms);    // at arm
void sdlog_stop(const char *why, uint32_t now_ms);              // at disarm
// Every millisecond with IMU1's bias-removed gyro and accelerometer and the raw samples of both.
// True when a record is due; then call sdlog_push.
bool sdlog_accumulate(const float gyro_dps[3], const float accel_g[3], const sdlog_tick_t *tick);
void sdlog_push(const fl_sample_t *s, const sdlog_extra_t *x, uint32_t now_ms);
// A barometer step seen at `step_ms` while armed: its own record, stamped with that time.
void sdlog_event(const baro_event_t *e, uint32_t step_ms);
// Every pass of the main loop: moves the ring to the card. Never waits.
void sdlog_poll(uint32_t now_ms);
// True when the last flight's file waits to be closed; then call sdlog_prepare (it blocks).
bool sdlog_close_due(uint32_t now_ms);
// One line: what the logger is doing, or why it is off.
const char *sdlog_status(void);
