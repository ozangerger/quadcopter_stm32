// Mahony complementary filter. Quaternion q rotates body (FRD) to world (NED).
// See docs/control.md "Attitude estimation".
#pragma once
#include <stdbool.h>

typedef struct {
    float q[4];            // w, x, y, z
    float kp;              // accel correction gain (rad/s per unit error)
    bool  initialised;
    bool  accel_used;      // last update applied the accel correction
} attitude_t;

void attitude_init(attitude_t *a, float kp);
// gyro in deg/s (bias removed), accel in g, both body FRD. dt in seconds.
void attitude_update(attitude_t *a, const float gyro_dps[3], const float accel_g[3], float dt);
// ZYX Euler angles in degrees: roll (right side down +), pitch (nose up +), yaw (nose right +).
void attitude_euler_deg(const attitude_t *a, float *roll, float *pitch, float *yaw);
