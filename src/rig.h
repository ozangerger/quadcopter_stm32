// Single-axis rig tuning (PROPS ON, quad held on a rod). Only the free axis is
// driven, the integrator runs once the throttle is up, the gains can be changed
// from the console while disarmed, and the last seconds of each armed run are
// kept in RAM for `l` to print. See docs/rig_test.md.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "controller.h"

#define RIG_TILT_MAX_DEG   45.0f    // disarm past this ...
#define RIG_TILT_MS        100u     // ... for this long
#define RIG_I_MIN_THR_US   1200u    // integrator runs from this average output
#define FLIGHT_I_MIN_THR_US 1390u   // same, in normal mode (hover is about 1385-1425)
#define RIG_LOG_MS         5u       // log period while armed (200 Hz)
#define RIG_LOG_LEN        3000u    // 15 s

void rig_enter(controller_t *c);
void rig_leave(controller_t *c);
bool rig_active(void);
unsigned rig_axis_index(void);      // gyro axis logged and tuned: 0 = roll, 1 = pitch
// False with the rod along an arm: the controller can't know which arm, so the
// integrator would wind up against the rod.
bool rig_integrator_allowed(void);
// Returns true if the key was a rig command.
bool rig_key(int key, controller_t *c, bool armed);

void rig_log_clear(void);
void rig_log_add(const ctrl_out_t *o, float angle_deg, float raw_rate_dps, float throttle_us);
void rig_dump_tick(void);           // every millisecond: prints a few lines
