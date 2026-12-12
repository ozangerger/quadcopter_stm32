#include "controller.h"
#include <math.h>

#define DEG2RAD        0.017453293f
#define PI_F           3.14159265f

#define GYRO_LPF_HZ    80.0f
#define DTERM_LPF_HZ   50.0f
#define MAX_ANGLE      (30.0f * DEG2RAD)
#define MAX_RP_RATE    (150.0f * DEG2RAD)
#define MAX_YAW_RATE   (90.0f * DEG2RAD)
// Integrator limit per axis (roll, pitch, yaw), on the 1.0 = 1000 us scale: 50, 50, 60 us.
// It has to cover a centre-of-gravity offset (about 35 us at hover for 1.5 cm).
static const float I_LIMIT[3] = { 0.05f, 0.05f, 0.06f };
#define YAW_LIMIT      0.2f
#define DEADBAND_US    8

static const ctrl_gains_t FIRST_GAINS = {
    .kp = { 0.02f,   0.02f,   0.2f  },   // roll/pitch near the design value, retune after the S1-S4 wiring fix
    .ki = { 0.04f,   0.04f,   0.05f },
    .kd = { 0.0f,    0.0f,    0.0f  },   // roll/pitch D off: it amplified a 40 Hz pitch vibration
    .angle_p = 3.0f,
};

// Columns: roll, pitch, yaw (docs/control.md "Mixer").
static const float MIX[4][3] = {
    { -1,  1,  1 },     // M1 front-right, CCW
    { -1, -1, -1 },     // M2 rear-right,  CW
    {  1, -1,  1 },     // M3 rear-left,   CCW
    {  1,  1, -1 },     // M4 front-left,  CW
};

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

static float stick(uint16_t us)
{
    int d = (int)us - 1500;
    if (d > -DEADBAND_US && d < DEADBAND_US) return 0;
    return clampf(d / 500.0f, -1, 1);
}

void ctrl_sticks_from_rc(const uint16_t *ch, ctrl_sticks_t *s)
{
    s->roll     = stick(ch[0]);
    s->pitch    = -stick(ch[1]);        // stick up reads 2000 and means nose down
    s->yaw      = stick(ch[3]);
    s->throttle = clampf((ch[2] - 1000) / 1000.0f, 0, 1);
}

// Second-order Butterworth low-pass.
static void biquad_lowpass(biquad_t *f, float cutoff_hz, float sample_hz)
{
    float k = tanf(PI_F * cutoff_hz / sample_hz), q = 0.70710678f;
    float n = 1.0f / (1.0f + k / q + k * k);
    f->b0 = k * k * n;
    f->b1 = 2 * f->b0;
    f->b2 = f->b0;
    f->a1 = 2 * (k * k - 1) * n;
    f->a2 = (1 - k / q + k * k) * n;
    f->z1 = f->z2 = 0;
}

static float biquad_apply(biquad_t *f, float x)
{
    float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}

void controller_init(controller_t *c, float sample_hz)
{
    for (int i = 0; i < 3; i++) {
        biquad_lowpass(&c->gyro_lpf[i], GYRO_LPF_HZ, sample_hz);
        c->prev_rate[i] = c->d_lpf[i] = c->integ[i] = 0;
    }
    c->started = false;
    c->gains = FIRST_GAINS;
    c->axes = CTRL_ALL;
}

// Throttle gives way to attitude: scale the corrections if they cannot fit
// between idle and full, then shift the throttle so that they do.
static void mix(float throttle, const float torque[3], float motor[4])
{
    float corr[4], lo = 0, hi = 0;
    for (int m = 0; m < 4; m++) {
        corr[m] = MIX[m][0] * torque[0] + MIX[m][1] * torque[1] + MIX[m][2] * torque[2];
        lo = fminf(lo, corr[m]);
        hi = fmaxf(hi, corr[m]);
    }
    float range = 1.0f - CTRL_IDLE;
    if (hi - lo > range) {
        float k = range / (hi - lo);
        for (int m = 0; m < 4; m++) corr[m] *= k;
        lo *= k;
        hi *= k;
    }
    float t = clampf(CTRL_IDLE + throttle * range, CTRL_IDLE - lo, 1.0f - hi);
    for (int m = 0; m < 4; m++) motor[m] = clampf(t + corr[m], CTRL_IDLE, 1.0f);
}

void controller_update(controller_t *c, float roll_deg, float pitch_deg, const float gyro_dps[3],
                       const ctrl_sticks_t *s, bool integrate, float dt, ctrl_out_t *out)
{
    // Angle loop for roll and pitch; the yaw stick sets a rate directly.
    float sp[3];
    out->angle_sp[0] = s->roll * MAX_ANGLE;
    out->angle_sp[1] = s->pitch * MAX_ANGLE;
    sp[0] = clampf(c->gains.angle_p * (out->angle_sp[0] - roll_deg  * DEG2RAD), -MAX_RP_RATE, MAX_RP_RATE);
    sp[1] = clampf(c->gains.angle_p * (out->angle_sp[1] - pitch_deg * DEG2RAD), -MAX_RP_RATE, MAX_RP_RATE);
    sp[2] = s->yaw * MAX_YAW_RATE;

    float alpha = dt / (dt + 1.0f / (2 * PI_F * DTERM_LPF_HZ));
    for (int i = 0; i < 3; i++) {
        float rate = biquad_apply(&c->gyro_lpf[i], gyro_dps[i] * DEG2RAD);
        float accel = c->started ? (rate - c->prev_rate[i]) / dt : 0;
        c->prev_rate[i] = rate;
        c->d_lpf[i] += alpha * (accel - c->d_lpf[i]);

        float err = sp[i] - rate;
        bool on = c->axes & (1u << i);
        c->integ[i] = integrate && on
                    ? clampf(c->integ[i] + c->gains.ki[i] * err * dt, -I_LIMIT[i], I_LIMIT[i]) : 0;
        out->torque[i] = on ? c->gains.kp[i] * err + c->integ[i]
                              - c->gains.kd[i] * c->d_lpf[i]               // D on measurement
                            : 0;
        out->rate_sp[i] = sp[i];
        out->rate[i] = rate;
        out->integ[i] = c->integ[i];
    }
    c->started = true;
    out->torque[2] = clampf(out->torque[2], -YAW_LIMIT, YAW_LIMIT);
    mix(s->throttle, out->torque, out->motor);
}
