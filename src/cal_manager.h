// Runs the gyro calibration at boot and when triggered by radio switch SwC,
// holds the resulting gyro biases and level trim. See docs/calibration.md.
#pragma once
#include <stdbool.h>
#include "drivers/ibus.h"
#include "drivers/icm426xx.h"

#define CAL_NUM_IMUS 2

void cal_boot_start(const bool imu_ok[CAL_NUM_IMUS]);
void cal_feed(int imu, const icm_sample_t *s);      // every IMU sample (1 kHz); accel in IMU1's axes
void cal_abort(int imu);                             // stop waiting for an IMU that has failed
void cal_rc_update(const ibus_state_t *rc, uint32_t now_ms);
void cal_rc_reset(void);                             // forget SwC (call while armed)
bool cal_busy(void);                                 // a calibration window is running
bool cal_gyro_ready(int imu);                        // bias valid for this IMU
void cal_correct_gyro(int imu, const float in_dps[3], float out_dps[3]);
void cal_level_trim(float *roll_deg, float *pitch_deg);
void cal_print_status(void);
