// Health of the two IMUs and their combination into the one gyro and accelerometer the
// estimator and controller use. Pure code, tested on the PC (tests/imufusion).
//
// Both healthy and calibrated: the average of the two, IMU2 first turned into IMU1's axes.
// One faulty: the other alone, whichever it is.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define IMUF_N 2

// Faults after this many ticks in a row (1 tick = 1 ms).
#define IMUF_NO_REPLY_TICKS  5      // SPI transfer failed
#define IMUF_BAD_TICKS       20     // invalid marker, or all zeros / all ones
#define IMUF_FROZEN_TICKS    50     // exactly the same 12 bytes
#define IMUF_STALE_TICKS     20     // no new sample flagged by the chip
#define IMUF_RECOVER_TICKS   1000   // good ticks before a faulty IMU is taken back (disarmed only)

// The two disagree when the low-passed difference stays above these.
// Flight 41, both healthy: at most 11 dps and 0.29 g.
#define IMUF_GYRO_DIFF_DPS    20.0f   // after a 10 Hz low-pass
#define IMUF_GYRO_DIFF_TICKS  200
#define IMUF_ACC_DIFF_G       0.5f    // after a 2 Hz low-pass
#define IMUF_ACC_DIFF_TICKS   500

typedef enum {
    IMUF_OK,
    IMUF_ABSENT,        // failed to initialise
    IMUF_NO_REPLY,
    IMUF_BAD_DATA,
    IMUF_FROZEN,
    IMUF_STALE,
    IMUF_DISAGREES,     // answers normally, but was judged the wrong one of the two
} imuf_health_t;

typedef struct {
    bool    got;                        // the read succeeded this tick
    bool    fresh;                      // the chip had a new sample
    int16_t raw[6];                     // gyro x,y,z then accel x,y,z as read
    float   gyro[3];                    // bias corrected, this IMU's body axes, deg/s
    float   accel[3];                   // this IMU's body axes, g
    bool    calibrated;                 // its gyro bias is known
} imuf_in_t;

typedef struct {
    imuf_health_t health;
    int16_t  last_raw[6];
    unsigned no_reply, bad, frozen, stale, good;    // ticks in a row
    float    gyro_lp[3], acc_lp[3];                 // in IMU1's axes, for comparing the two
    float    prev_gyro[3], rough;                   // tick-to-tick gyro noise, deg/s
    bool     primed;
} imuf_imu_t;

typedef struct {
    imuf_imu_t imu[IMUF_N];
    unsigned   gyro_diff, acc_diff, agree;          // ticks in a row
} imuf_t;

void imuf_init(imuf_t *f, const bool present[IMUF_N]);

// One 1 kHz tick. Returns which IMUs went into gyro/accel (bit 0: IMU1, bit 1: IMU2);
// 0 means there is no usable IMU and the outputs are untouched.
unsigned imuf_step(imuf_t *f, const imuf_in_t in[IMUF_N], bool armed, float gyro[3], float accel[3]);

// Turn a vector of this IMU's body axes into IMU1's (nothing to do for IMU1).
void imuf_align(int imu, const float in[3], float out[3]);

imuf_health_t imuf_health(const imuf_t *f, int imu);
const char *imuf_health_str(imuf_health_t h);
