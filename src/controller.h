// Angle loop, rate PID and X mixer (docs/control.md). Pure maths: it computes
// motor commands and never touches the outputs.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define CTRL_IDLE  0.10f        // lowest command of a running motor (1100 us)

typedef struct {
    float roll, pitch, yaw;     // -1..1: right side down +, nose up +, nose right +
    float throttle;             // 0..1
} ctrl_sticks_t;

typedef struct { float b0, b1, b2, a1, a2, z1, z2; } biquad_t;

typedef struct {
    biquad_t gyro_lpf[3];
    float    prev_rate[3];      // rad/s, filtered
    float    d_lpf[3];          // rad/s^2
    float    integ[3];
    bool     started;
} controller_t;

typedef struct {
    float torque[3];            // roll, pitch, yaw commands into the mixer
    float motor[4];             // M1..M4, CTRL_IDLE..1
} ctrl_out_t;

// Receiver channels (us, CH1 first) to stick values.
void ctrl_sticks_from_rc(const uint16_t *ch, ctrl_sticks_t *s);
void controller_init(controller_t *c, float sample_hz);
// roll/pitch in degrees (level trim applied), gyro in deg/s (bias removed),
// both body FRD. `integrate` is false unless airborne.
void controller_update(controller_t *c, float roll_deg, float pitch_deg, const float gyro_dps[3],
                       const ctrl_sticks_t *s, bool integrate, float dt, ctrl_out_t *out);
