// On-board flight log, for runs with the USB cable unplugged (docs/flight_log.md).
// While armed with the throttle stick up, roll and pitch, the setpoints, gyro, controller output, the
// motor pulses and the battery voltage are stored every 10 ms in a ring in AXI
// SRAM. Logging stops at disarm, so the last samples are the moment of the
// cut-off. After a disarm, plug USB in and press `l`. The log is RAM only: it
// is lost when the board loses power or resets, and cleared at the next arm.
#pragma once
#include <stdint.h>
#include "controller.h"

#define FLIGHTLOG_MS    10u       // log period (100 Hz)
#define FLIGHTLOG_LEN   3000u     // 30 s

void flightlog_clear(void);
// roll/pitch in degrees (level trim applied), gyro in deg/s, thr_us = average
// throttle request, motor_us = the pulses sent to M1..M4.
void flightlog_add(float roll_deg, float pitch_deg, const float gyro_dps[3],
                   const ctrl_out_t *o, float thr_us, const uint16_t motor_us[4], float vbat);
// `why` is the reason of the last disarm, printed above the data.
void flightlog_dump_start(const char *why);
void flightlog_dump_tick(void);   // every millisecond: prints a few lines
