// Gyro bias (and optional level trim) from a 2 s still window.
// See docs/calibration.md sections 2 and 3.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define GYROCAL_SAMPLES     2000     // 2 s at 1 kHz
#define GYROCAL_MAX_STD     0.5f     // deg/s per axis
#define GYROCAL_MAX_P2P     3.0f     // deg/s per axis
#define GYROCAL_ACC_TOL     0.05f    // |a| within 1 g +- this
#define GYROCAL_MAX_BIAS    5.0f     // deg/s: above = sensor fault
#define LEVEL_MAX_TRIM_DEG  10.0f

typedef enum {
    GYROCAL_IDLE,
    GYROCAL_RUNNING,
    GYROCAL_DONE,
    GYROCAL_FAIL_MOVED,      // not still during the window
    GYROCAL_FAIL_BIAS,       // bias too large: sensor fault
    GYROCAL_FAIL_LEVEL,      // level trim requested but board tilted > 10 deg
} gyrocal_status_t;

typedef struct {
    // window accumulators
    uint32_t n;
    double   gsum[3], gsumsq[3], asum[3];
    float    gmin[3], gmax[3];
    float    amag_min, amag_max;
    bool     want_level;
    gyrocal_status_t status;

    // results
    float bias_dps[3];
    float trim_roll_deg, trim_pitch_deg;
    float last_std[3], last_p2p[3];
} gyrocal_t;

void gyrocal_start(gyrocal_t *c, bool with_level);
// Feed one body-frame sample (deg/s, g). Returns the status after this sample.
gyrocal_status_t gyrocal_feed(gyrocal_t *c, const float gyro_dps[3], const float accel_g[3]);
const char *gyrocal_status_str(gyrocal_status_t s);
