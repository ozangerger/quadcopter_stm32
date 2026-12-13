#include "imu_fusion.h"
#include <math.h>
#include <string.h>

// How IMU2 sits relative to IMU1 (both soldered on the board): about -0.76, -0.17,
// -0.09 deg around x, y, z, measured from the gyros in flight 41 (scripts/replay_att.py).
static const float IMU2_TO_IMU1[3][3] = {
    {  0.999995f,  0.001543f, -0.002883f },
    { -0.001505f,  0.999912f,  0.013206f },
    {  0.002903f, -0.013202f,  0.999909f },
};

// A read this doubtful is left out at once, long before it counts as a fault.
#define SKIP_REPEATS  4      // the same data this many ticks in a row
#define SKIP_STALE    3

#define GYRO_LP_A   0.061f   // 10 Hz at 1 kHz
#define ACC_LP_A    0.0125f  // 2 Hz
#define ROUGH_A     0.002f   // ~0.5 s

void imuf_align(int imu, const float in[3], float out[3])
{
    float v[3] = { in[0], in[1], in[2] };
    for (int i = 0; i < 3; i++)
        out[i] = imu == 1 ? IMU2_TO_IMU1[i][0] * v[0] + IMU2_TO_IMU1[i][1] * v[1] + IMU2_TO_IMU1[i][2] * v[2]
                          : v[i];
}

void imuf_init(imuf_t *f, const bool present[IMUF_N])
{
    memset(f, 0, sizeof(*f));
    for (int i = 0; i < IMUF_N; i++) f->imu[i].health = present[i] ? IMUF_OK : IMUF_ABSENT;
}

imuf_health_t imuf_health(const imuf_t *f, int imu) { return f->imu[imu].health; }

const char *imuf_health_str(imuf_health_t h)
{
    switch (h) {
    case IMUF_OK:        return "ok";
    case IMUF_ABSENT:    return "not detected";
    case IMUF_NO_REPLY:  return "not answering";
    case IMUF_BAD_DATA:  return "invalid data";
    case IMUF_FROZEN:    return "data frozen";
    case IMUF_STALE:     return "no new samples";
    case IMUF_DISAGREES: return "disagrees with the other IMU";
    }
    return "?";
}

// The chip marks data it does not have as -32768 (reset or disabled sensor); a dead
// bus reads all zeros or all ones.
static bool invalid(const int16_t raw[6])
{
    int zeros = 0, ones = 0;
    for (int k = 0; k < 6; k++) {
        if (raw[k] == INT16_MIN) return true;
        zeros += raw[k] == 0;
        ones += raw[k] == -1;
    }
    return zeros == 6 || ones == 6;
}

static void count(unsigned *n, bool bad) { *n = bad ? *n + 1 : 0; }

// Returns true if this tick's sample can be used.
static bool check(imuf_imu_t *u, const imuf_in_t *in, bool armed)
{
    if (u->health == IMUF_ABSENT) return false;

    count(&u->no_reply, !in->got);
    if (in->got) {
        count(&u->bad, invalid(in->raw));
        count(&u->frozen, memcmp(in->raw, u->last_raw, sizeof(u->last_raw)) == 0);
        count(&u->stale, !in->fresh);
        memcpy(u->last_raw, in->raw, sizeof(u->last_raw));
    }

    imuf_health_t fault = u->no_reply >= IMUF_NO_REPLY_TICKS ? IMUF_NO_REPLY
                        : u->bad      >= IMUF_BAD_TICKS      ? IMUF_BAD_DATA
                        : u->frozen   >= IMUF_FROZEN_TICKS   ? IMUF_FROZEN
                        : u->stale    >= IMUF_STALE_TICKS    ? IMUF_STALE : IMUF_OK;
    bool usable = in->got && u->bad == 0 && u->frozen < SKIP_REPEATS && u->stale < SKIP_STALE;

    u->good = usable ? u->good + 1 : 0;
    if (fault != IMUF_OK)
        u->health = fault;
    else if (u->health != IMUF_OK && u->health != IMUF_DISAGREES
             && !armed && u->good >= IMUF_RECOVER_TICKS)
        u->health = IMUF_OK;              // in flight a faulty IMU stays out
    return usable && (u->health == IMUF_OK || u->health == IMUF_DISAGREES);
}

static float dist3(const float a[3], const float b[3])
{
    float s = 0;
    for (int k = 0; k < 3; k++) s += (a[k] - b[k]) * (a[k] - b[k]);
    return sqrtf(s);
}

static float norm3(const float a[3]) { return sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

// Two sensors cannot outvote each other: this is a judgement, not a proof.
static int suspect(const imuf_t *f, bool gyro, bool armed)
{
    const imuf_imu_t *a = &f->imu[0], *b = &f->imu[1];
    if (gyro && !armed) {                     // on the ground the true rate is close to zero
        float na = norm3(a->gyro_lp), nb = norm3(b->gyro_lp);
        if (na < 5.0f && nb > IMUF_GYRO_DIFF_DPS * 0.75f) return 1;
        if (nb < 5.0f && na > IMUF_GYRO_DIFF_DPS * 0.75f) return 0;
    }
    if (!gyro) {                              // the average specific force stays near 1 g
        float ea = fabsf(norm3(a->acc_lp) - 1.0f), eb = fabsf(norm3(b->acc_lp) - 1.0f);
        if (eb > ea + 0.2f) return 1;
        if (ea > eb + 0.2f) return 0;
    }
    if (b->rough > 3.0f * a->rough) return 1;
    if (a->rough > 3.0f * b->rough) return 0;
    return 1;                                 // nothing to tell them apart: keep IMU1
}

static void compare(imuf_t *f, bool armed)
{
    imuf_imu_t *a = &f->imu[0], *b = &f->imu[1];
    float dg = dist3(a->gyro_lp, b->gyro_lp), da = dist3(a->acc_lp, b->acc_lp);
    count(&f->gyro_diff, dg > IMUF_GYRO_DIFF_DPS);
    count(&f->acc_diff, da > IMUF_ACC_DIFF_G);
    count(&f->agree, dg < IMUF_GYRO_DIFF_DPS * 0.5f && da < IMUF_ACC_DIFF_G * 0.5f);

    bool gyro = f->gyro_diff >= IMUF_GYRO_DIFF_TICKS;
    if (a->health == IMUF_OK && b->health == IMUF_OK) {
        if (gyro || f->acc_diff >= IMUF_ACC_DIFF_TICKS)
            f->imu[suspect(f, gyro, armed)].health = IMUF_DISAGREES;
    } else if (!armed && f->agree >= IMUF_RECOVER_TICKS) {
        for (int i = 0; i < IMUF_N; i++)
            if (f->imu[i].health == IMUF_DISAGREES) f->imu[i].health = IMUF_OK;
    }
}

unsigned imuf_step(imuf_t *f, const imuf_in_t in[IMUF_N], bool armed, float gyro[3], float accel[3])
{
    bool usable[IMUF_N];
    float g[IMUF_N][3] = { { 0 } }, a[IMUF_N][3] = { { 0 } };

    for (int i = 0; i < IMUF_N; i++) {
        imuf_imu_t *u = &f->imu[i];
        usable[i] = check(u, &in[i], armed) && in[i].calibrated;
        if (!usable[i]) continue;
        imuf_align(i, in[i].gyro, g[i]);
        imuf_align(i, in[i].accel, a[i]);
        if (!u->primed) {
            u->primed = true;
            memcpy(u->gyro_lp, g[i], sizeof(u->gyro_lp));
            memcpy(u->acc_lp, a[i], sizeof(u->acc_lp));
            memcpy(u->prev_gyro, g[i], sizeof(u->prev_gyro));
        }
        u->rough += (dist3(g[i], u->prev_gyro) - u->rough) * ROUGH_A;
        for (int k = 0; k < 3; k++) {
            u->gyro_lp[k] += (g[i][k] - u->gyro_lp[k]) * GYRO_LP_A;
            u->acc_lp[k] += (a[i][k] - u->acc_lp[k]) * ACC_LP_A;
            u->prev_gyro[k] = g[i][k];
        }
    }

    if (usable[0] && usable[1]) compare(f, armed);

    unsigned mask = 0, n = 0;
    for (int i = 0; i < IMUF_N; i++) {
        if (usable[i] && f->imu[i].health == IMUF_OK) { mask |= 1u << i; n++; }
    }
    // The one judged wrong still beats none at all, if the other has stopped working.
    if (!n) {
        for (int i = 0; i < IMUF_N; i++)
            if (usable[i] && f->imu[1 - i].health != IMUF_OK) { mask = 1u << i; n = 1; break; }
    }
    if (!n) return 0;

    for (int k = 0; k < 3; k++) {
        gyro[k] = ((mask & 1 ? g[0][k] : 0) + (mask & 2 ? g[1][k] : 0)) / (float)n;
        accel[k] = ((mask & 1 ? a[0][k] : 0) + (mask & 2 ? a[1][k] : 0)) / (float)n;
    }
    return mask;
}
