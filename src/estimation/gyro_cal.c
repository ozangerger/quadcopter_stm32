#include "gyro_cal.h"
#include <math.h>
#include <string.h>

#define RAD2DEG 57.29578f

static void reset_window(gyrocal_t *c)
{
    c->n = 0;
    for (int i = 0; i < 3; i++) {
        c->gsum[i] = c->gsumsq[i] = c->asum[i] = 0;
        c->gmin[i] = 1e9f;
        c->gmax[i] = -1e9f;
    }
    c->amag_min = 1e9f;
    c->amag_max = -1e9f;
}

void gyrocal_start(gyrocal_t *c, bool with_level)
{
    reset_window(c);
    c->want_level = with_level;
    c->status = GYROCAL_RUNNING;
}

gyrocal_status_t gyrocal_feed(gyrocal_t *c, const float g[3], const float a[3])
{
    if (c->status != GYROCAL_RUNNING) return c->status;

    for (int i = 0; i < 3; i++) {
        c->gsum[i] += g[i];
        c->gsumsq[i] += (double)g[i] * g[i];
        c->asum[i] += a[i];
        if (g[i] < c->gmin[i]) c->gmin[i] = g[i];
        if (g[i] > c->gmax[i]) c->gmax[i] = g[i];
    }
    float amag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (amag < c->amag_min) c->amag_min = amag;
    if (amag > c->amag_max) c->amag_max = amag;

    if (++c->n < GYROCAL_SAMPLES) return c->status;

    // Window complete: check stillness.
    bool still = c->amag_min > 1.0f - GYROCAL_ACC_TOL && c->amag_max < 1.0f + GYROCAL_ACC_TOL;
    float mean[3];
    for (int i = 0; i < 3; i++) {
        mean[i] = (float)(c->gsum[i] / c->n);
        double var = c->gsumsq[i] / c->n - (double)mean[i] * mean[i];
        c->last_std[i] = var > 0 ? (float)sqrt(var) : 0.0f;
        c->last_p2p[i] = c->gmax[i] - c->gmin[i];
        if (c->last_std[i] > GYROCAL_MAX_STD || c->last_p2p[i] > GYROCAL_MAX_P2P) still = false;
    }
    if (!still) return c->status = GYROCAL_FAIL_MOVED;

    for (int i = 0; i < 3; i++)
        if (fabsf(mean[i]) > GYROCAL_MAX_BIAS) return c->status = GYROCAL_FAIL_BIAS;

    if (c->want_level) {
        // Mean specific force in FRD: level board reads (0, 0, -1).
        float ax = (float)(c->asum[0] / c->n), ay = (float)(c->asum[1] / c->n), az = (float)(c->asum[2] / c->n);
        float roll  = atan2f(-ay, -az) * RAD2DEG;
        float pitch = atan2f(ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
        if (fabsf(roll) > LEVEL_MAX_TRIM_DEG || fabsf(pitch) > LEVEL_MAX_TRIM_DEG)
            return c->status = GYROCAL_FAIL_LEVEL;
        c->trim_roll_deg = roll;
        c->trim_pitch_deg = pitch;
    }

    memcpy(c->bias_dps, mean, sizeof(mean));
    return c->status = GYROCAL_DONE;
}

const char *gyrocal_status_str(gyrocal_status_t s)
{
    switch (s) {
    case GYROCAL_IDLE:       return "idle";
    case GYROCAL_RUNNING:    return "running";
    case GYROCAL_DONE:       return "done";
    case GYROCAL_FAIL_MOVED: return "FAILED: board moved";
    case GYROCAL_FAIL_BIAS:  return "FAILED: bias too large (sensor fault?)";
    case GYROCAL_FAIL_LEVEL: return "FAILED: not level (> 10 deg)";
    }
    return "?";
}
