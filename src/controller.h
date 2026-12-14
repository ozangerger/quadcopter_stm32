// Angle loop, rate PID and X mixer (docs/control.md). Pure maths: it computes
// motor commands and never touches the outputs.
#pragma once
#include <stdbool.h>
#include <stdint.h>

// Lowest command of a running motor (1150 us): below this not every motor
// started with its propeller on.
#define CTRL_IDLE  0.15f
// Highest command of a single motor (1700 us). The mixer keeps every motor
// under it by lowering the collective, so roll and pitch keep their authority. Must equal
// ARM_MOTOR_MAX_US (arming.h), which only clips as a backstop.
#define CTRL_MOTOR_MAX  0.70f

#define CTRL_ROLL   1u
#define CTRL_PITCH  2u
#define CTRL_YAW    4u
#define CTRL_ALL    7u

// Delay predictor (docs/control.md, "Delay predictor"): how far ahead it looks, in control steps.
#define CTRL_PRED_STEPS 30

typedef struct {
    float roll, pitch, yaw;     // -1..1: right side down +, nose up +, nose right +
    float throttle;             // 0..1, after battery compensation
    float throttle_ref;         // 0..1, before it (0 = same as throttle); yaw bias is fitted on this
    bool  predictor;            // switch: the predictor set instead of `gains`, roll and pitch
    bool  motors_running;       // the command reaches the motors (the predictor follows only then)
} ctrl_sticks_t;

typedef struct { float b0, b1, b2, a1, a2, z1, z2; } biquad_t;

typedef struct {
    float kp[3], ki[3], kd[3];  // rate loop: roll, pitch, yaw
    float angle_p;              // angle loop, roll and pitch
} ctrl_gains_t;

typedef struct {
    ctrl_gains_t gains;         // controller_init sets the first values
    unsigned axes;              // CTRL_* bits that may produce a command
    biquad_t gyro_lpf[3];
    float    prev_rate[3];      // rad/s, filtered
    float    d_lpf[3];          // rad/s^2
    float    integ[3];
    float    prev_asp[2];       // rad, previous angle setpoint (roll, pitch)
    float    asp_rate[2];       // rad/s, filtered rate of change of the angle setpoint
    float    yaw_ref;           // rad, -pi..pi: heading the drone is to follow
    float    yaw_ref_rate;      // rad/s: how fast the yaw stick is moving it
    int      yaw_sat;           // +1/-1: yaw torque was limited (cap or YAW_LIMIT), last step
    int      motor_sat[4];      // +1/-1: motor held at the ceiling/idle by the mixer, last step
    float    pred_hist[2][CTRL_PRED_STEPS]; // roll, pitch: predicted motor state of past steps
    float    pred_motor[2];     // motor state CTRL_PRED_STEPS ahead, from the commands sent
    float    pred_trim[2];      // integrator part that only holds a steady offset
    unsigned pred_pos;          // next slot of pred_hist
    bool     started;
} controller_t;

typedef struct {
    float torque[3];            // roll, pitch, yaw commands into the mixer
    float motor[4];             // M1..M4, CTRL_IDLE..1
    float rate_sp[3];           // rad/s
    float rate[3];              // rad/s, filtered gyro
    float integ[3];
    float angle_sp[2];          // rad
} ctrl_out_t;

// Receiver channels (us, CH1 first) to stick values.
void ctrl_sticks_from_rc(const uint16_t *ch, ctrl_sticks_t *s);
void controller_init(controller_t *c, float sample_hz);
// roll/pitch in degrees (level trim applied), yaw in degrees (relative heading, nose right +,
// any wrap), gyro in deg/s (bias removed), both body FRD. `integrate` is false unless airborne.
// The roll and pitch set in use: the predictor's, or `gains`.
const ctrl_gains_t *controller_gains(const controller_t *c, bool predictor);
void controller_update(controller_t *c, float roll_deg, float pitch_deg, float yaw_deg,
                       const float gyro_dps[3], const ctrl_sticks_t *s, bool integrate, float dt,
                       ctrl_out_t *out);
