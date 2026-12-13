// Throttle-tracked notch bank for the gyro. Motor vibration shows up at the
// motor frequency f1 and its multiples; f1 follows the throttle before battery
// compensation (compensation raises the motor throttle as the pack sags, the
// motor speed stays): f1 = -121.9 + 0.1331 * thr_us, Hz. Slope from the raw
// capture of flight 10, offset fitted to flights 23-35 (11.3-12.3 V).
#pragma once
#include <math.h>

#define NOTCH_N 3                 // 1x, 2x, 3x f1
#define NOTCH_Q 3.0f
#define NOTCH_RES_HZ 62.0f        // fixed, roll and pitch: a resonance that does not follow the throttle

typedef struct {
    float b0, b1, b2, a1, a2;     // shared by the three gyro axes
    float z1[3], z2[3];
    float f;
} notch_t;

static inline void notch_set(notch_t *n, float f_hz, float fs_hz)
{
    float w0 = 6.2831853f * f_hz / fs_hz;
    float al = sinf(w0) / (2.0f * NOTCH_Q), c = cosf(w0), a0 = 1.0f + al;
    n->b0 = 1.0f / a0; n->b1 = -2.0f * c / a0; n->b2 = 1.0f / a0;
    n->a1 = -2.0f * c / a0; n->a2 = (1.0f - al) / a0;
    n->f = f_hz;
}

static inline float notch_apply(notch_t *n, int axis, float x)
{
    float y = n->b0 * x + n->z1[axis];
    n->z1[axis] = n->b1 * x - n->a1 * y + n->z2[axis];
    n->z2[axis] = n->b2 * x - n->a2 * y;
    return y;
}

// Motor frequency from the throttle before battery compensation (us), clamped to what was measured.
static inline float notch_f1_from_thr(float thr_us)
{
    float f = -121.9f + 0.1331f * thr_us;
    return f < 30.0f ? 30.0f : (f > 110.0f ? 110.0f : f);
}
