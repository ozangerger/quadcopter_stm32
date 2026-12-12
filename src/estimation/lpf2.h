// 2nd-order Butterworth low-pass (direct form II transposed), for the
// accelerometer in front of the attitude filter.
#pragma once
#include <math.h>
#include <stdbool.h>

typedef struct { float b0, b1, b2, a1, a2, z1, z2; bool primed; } lpf2_t;

static inline void lpf2_init(lpf2_t *f, float fc_hz, float fs_hz)
{
    float k = tanf(3.14159265f * fc_hz / fs_hz);
    float n = 1.0f / (1.0f + 1.41421356f * k + k * k);
    f->b0 = k * k * n; f->b1 = 2 * f->b0; f->b2 = f->b0;
    f->a1 = 2 * (k * k - 1) * n;
    f->a2 = (1.0f - 1.41421356f * k + k * k) * n;
    f->z1 = f->z2 = 0; f->primed = false;
}

static inline float lpf2_apply(lpf2_t *f, float x)
{
    if (!f->primed) {                      // start at the input: no step response
        f->z1 = (1.0f - f->b0) * x;
        f->z2 = (f->b2 - f->a2) * x;
        f->primed = true;
    }
    float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}
