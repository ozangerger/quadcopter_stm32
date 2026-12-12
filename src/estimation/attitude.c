#include "attitude.h"
#include <math.h>

#define DEG2RAD 0.017453293f
#define RAD2DEG 57.29578f
#define ACC_GATE 0.25f   // use accel only when |a| (low-passed) is within 1 g +- this

void attitude_init(attitude_t *a, float kp)
{
    a->q[0] = 1; a->q[1] = a->q[2] = a->q[3] = 0;
    a->kp = kp;
    a->initialised = false;
    a->accel_used = false;
}

// Start from the accelerometer's roll/pitch (yaw 0) so the filter needs no settling time.
static void init_from_accel(attitude_t *a, const float acc[3])
{
    float roll  = atan2f(-acc[1], -acc[2]);
    float pitch = atan2f(acc[0], sqrtf(acc[1] * acc[1] + acc[2] * acc[2]));
    float cr = cosf(roll / 2), sr = sinf(roll / 2);
    float cp = cosf(pitch / 2), sp = sinf(pitch / 2);
    a->q[0] = cr * cp;
    a->q[1] = sr * cp;
    a->q[2] = cr * sp;
    a->q[3] = -sr * sp;
    a->initialised = true;
}

void attitude_update(attitude_t *a, const float g_dps[3], const float acc[3], float dt)
{
    if (!a->initialised) { init_from_accel(a, acc); return; }

    float q0 = a->q[0], q1 = a->q[1], q2 = a->q[2], q3 = a->q[3];
    float gx = g_dps[0] * DEG2RAD, gy = g_dps[1] * DEG2RAD, gz = g_dps[2] * DEG2RAD;

    // Accel correction. At rest the accelerometer reads -gravity = (0,0,-1) in
    // FRD, so -acc is the measured "down" direction; compare it with the
    // estimated down direction R^T * (0,0,1).
    float norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    a->accel_used = fabsf(norm - 1.0f) < ACC_GATE;
    if (a->accel_used) {
        float mx = -acc[0] / norm, my = -acc[1] / norm, mz = -acc[2] / norm;
        float vx = 2 * (q1 * q3 - q0 * q2);
        float vy = 2 * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
        float ex = my * vz - mz * vy;
        float ey = mz * vx - mx * vz;
        float ez = mx * vy - my * vx;
        gx += a->kp * ex;
        gy += a->kp * ey;
        gz += a->kp * ez;
    }

    // q_dot = 0.5 * q (x) (0, w)
    float h = 0.5f * dt;
    a->q[0] = q0 + h * (-q1 * gx - q2 * gy - q3 * gz);
    a->q[1] = q1 + h * ( q0 * gx + q2 * gz - q3 * gy);
    a->q[2] = q2 + h * ( q0 * gy - q1 * gz + q3 * gx);
    a->q[3] = q3 + h * ( q0 * gz + q1 * gy - q2 * gx);

    float n = sqrtf(a->q[0] * a->q[0] + a->q[1] * a->q[1] + a->q[2] * a->q[2] + a->q[3] * a->q[3]);
    for (int i = 0; i < 4; i++) a->q[i] /= n;
}

void attitude_euler_deg(const attitude_t *a, float *roll, float *pitch, float *yaw)
{
    float q0 = a->q[0], q1 = a->q[1], q2 = a->q[2], q3 = a->q[3];
    *roll  = atan2f(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)) * RAD2DEG;
    float s = 2 * (q0 * q2 - q3 * q1);
    if (s > 1) s = 1;
    if (s < -1) s = -1;
    *pitch = asinf(s) * RAD2DEG;
    *yaw   = atan2f(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3)) * RAD2DEG;
}
