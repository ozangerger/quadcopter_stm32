// On-board flight log, for runs with the USB cable unplugged (docs/flight_log.md).
// While armed with the throttle stick up, roll and pitch, the setpoints, gyro, controller output, the
// motor pulses and the battery voltage are stored every 20 ms in a ring in AXI
// SRAM. Logging stops at disarm, so the last samples are the moment of the
// cut-off. After a disarm, plug USB in and press `l`. The log is RAM only: it
// is lost when the board loses power or resets, and cleared at the next arm.
#pragma once
#include <stdint.h>
#include "controller.h"

#define FLIGHTLOG_MS    20u       // log period (50 Hz)
#define FLIGHTLOG_LEN   5000u     // 100 s

// Extra diagnostics for the attitude estimate: the accelerometer on its own,
// averaged over the 10 ms log period, and IMU2's own attitude filter.
typedef struct {
    float acc_roll, acc_pitch;   // deg, from the mean accel only (level trim applied)
    float acc_norm_g;            // mean |accel| in g
    float acc_vib_g;             // std of |accel| over the period, in g (vibration)
    float acc_used;              // samples in the period that passed the 1 g gate (0..FLIGHTLOG_MS)
    float i2_roll, i2_pitch;     // deg, IMU2 fused attitude (level trim applied)
    float baro_cm;               // cm above the pressure measured while disarmed (DPS310)
    float alt_cm, vz_cms;        // fused height and climb rate (accelerometer + baro)
    float alt_tgt_cm, alt_dthr_us; // hold target and the collective it adds
    float alt_hold;              // 0 off, 1 holding, 2 handing back
} fl_extra_t;

// One logged sample, as integers. The SD log (storage/sdlog.h) stores the same fields; keep
// scripts/sdlog2csv.py in step with this struct.
typedef struct {
    int16_t roll, pitch;            // 0.1 deg
    int16_t sp_roll, sp_pitch;      // 0.1 deg, angle wanted
    int16_t gyro_r, gyro_p;         // 0.1 deg/s, raw (bias removed)
    int16_t rate_r, rate_p;         // 0.1 deg/s, filtered
    int16_t tq_r, tq_p;             // 0.1 us per motor, controller output
    int16_t gyro_z, sp_z, rate_z;   // 0.1 deg/s: raw, wanted and filtered yaw rate
    int16_t tq_y;                   // 0.1 us per motor, yaw output
    int16_t int_r, int_p, int_y;    // 0.1 us per motor, integrator part of the output
    int16_t thr;                    // us, average throttle request
    int16_t m[4];                   // us, M1..M4
    int16_t vbat;                   // 0.01 V
    int16_t acc_roll, acc_pitch;    // 0.1 deg, accel only
    int16_t acc_norm;               // mg
    int16_t acc_vib;                // 0.1 mg, std of |accel|
    int16_t acc_used;               // samples per log period that passed the 1 g gate (0..FLIGHTLOG_MS)
    int16_t i2_roll, i2_pitch;      // 0.1 deg, IMU2
    int16_t baro_cm;                // cm above the disarmed pressure
    int16_t alt_cm, vz_cms, alt_tgt_cm, alt_dthr, alt_hold;
} fl_sample_t;

void flightlog_pack(fl_sample_t *s, float roll_deg, float pitch_deg, const float gyro_dps[3],
                    const ctrl_out_t *o, float thr_us, const uint16_t motor_us[4], float vbat,
                    const fl_extra_t *x);

void flightlog_clear(void);
// roll/pitch in degrees (level trim applied), gyro in deg/s, thr_us = average
// throttle request, motor_us = the pulses sent to M1..M4.
void flightlog_add(float roll_deg, float pitch_deg, const float gyro_dps[3],
                   const ctrl_out_t *o, float thr_us, const uint16_t motor_us[4], float vbat,
                   const fl_extra_t *x);
// `why` is the reason of the last disarm, printed above the data.
void flightlog_dump_start(const char *why);
void flightlog_dump_tick(void);   // every millisecond: prints a few lines

// Raw 1 kHz capture for finding the vibration frequency (FFT on the PC):
// the last RAWLOG_LEN samples while armed with the throttle stick up.
#define RAWLOG_LEN 2048u
void flightlog_raw_clear(void);
// gyro_f_pitch: pitch gyro after the notch bank, to check what the notch removes.
void flightlog_raw_add(const float gyro_dps[3], const float accel_g[3], float thr_us, float gyro_f_pitch);
void flightlog_raw_dump_start(void);

// System identification capture (motor lag): the last 20 s while armed with the throttle stick up,
// 250 Hz, each sample the mean of 4 samples at 1 kHz. Holds the inputs (motor pulses, torque
// commands, setpoints) next to the responses (gyro, accelerometer). Printed with `k`.
#define IDCAP_DIV   4u
#define IDCAP_LEN   1500u
void flightlog_idcap_clear(void);
// Call every millisecond with the raw (bias removed) gyro, the accelerometer, the stick collective
// in us, the motor pulses sent and the controller output.
void flightlog_idcap_add(const float gyro_dps[3], const float accel_g[3], float thr_us,
                         const uint16_t motor_us[4], const ctrl_out_t *o);
void flightlog_idcap_dump_start(void);
