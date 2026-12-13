#include "alt_hold.h"
#include <math.h>

static float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

void althold_init(althold_t *a)
{
    *a = (althold_t){ 0 };
}

void althold_predict(althold_t *a, float a_up, float dt)
{
    float acc = a_up - a->ba;
    a->h += a->v * dt + 0.5f * acc * dt * dt;
    a->v += acc * dt;
    a->time_s += dt;
}

void althold_baro(althold_t *a, float hb)
{
    float dt = a->time_s - a->baro_prev_s;
    a->baro_prev_s = a->time_s;
    if (dt <= 0 || dt > 0.5f) dt = 1.0f / 32.0f;
    float w = ALT_OMEGA, e = hb - a->h;
    a->h  += 3.0f * w * dt * e;
    a->v  += 3.0f * w * w * dt * e;
    a->ba -= w * w * w * dt * e;
}

float althold_step(althold_t *a, bool sw_on, bool armed, unsigned baro_age_ms,
                   float stick_pwm, float thr_stick, float us_per_unit, float dt)
{
    bool baro_ok = baro_age_ms < ALT_BARO_MAX_AGE_MS;
    if (!sw_on) a->latched = false;
    a->dthr_us = 0;

    if (a->state == ALT_OFF) {
        if (sw_on && !a->latched && armed && baro_ok && a->h > ALT_ENGAGE_M) {
            a->state = ALT_ACTIVE;
            a->target = clampf(a->h + a->v * 0.8f, ALT_FLOOR_M, ALT_MAX_M);
            a->stick0 = stick_pwm;
            a->base = thr_stick;
            a->integ = 0;
            a->hold_out = thr_stick;
        } else {
            return thr_stick;
        }
    }

    if (a->state == ALT_ACTIVE) {
        if (!sw_on || !armed || !baro_ok || a->h < ALT_RELEASE_M || thr_stick < 0.05f) {
            a->latched = true;                       // the switch has to go off before another try
            a->state = ALT_FADE;
            a->fade = 0;
            // Hand back without a thrust step: the collective the hold had added over the stick decays
            // slowly, and the pilot takes over by moving the stick. A cut stick or a disarm: at once.
            a->off = (!armed || thr_stick < 0.05f) ? 0.0f : a->hold_out - thr_stick;
        } else {
            float d = stick_pwm - a->stick0, vc = 0;
            if (d > ALT_STICK_DEAD_US)       vc = ALT_VUP_MPS   * clampf((d - ALT_STICK_DEAD_US) / (ALT_STICK_FULL_US - ALT_STICK_DEAD_US), 0, 1);
            else if (d < -ALT_STICK_DEAD_US) vc = -ALT_VDOWN_MPS * clampf((-d - ALT_STICK_DEAD_US) / (ALT_STICK_FULL_US - ALT_STICK_DEAD_US), 0, 1);
            a->vcmd = vc;
            a->target = clampf(a->target + vc * dt, ALT_FLOOR_M, ALT_MAX_M);
            float vt = clampf(vc + ALT_KH * (a->target - a->h), -1.5f, 1.5f);
            float ev = vt - a->v;
            a->integ = clampf(a->integ + ALT_KI_US * ev * dt, -ALT_I_MAX_US, ALT_I_MAX_US);
            a->dthr_us = clampf(ALT_KV_US * ev + a->integ, -ALT_DTHR_MAX_US, ALT_DTHR_MAX_US);
            a->hold_out = clampf(a->base + a->dthr_us / us_per_unit, 0.0f, 1.0f);
            return a->hold_out;
        }
    }

    // ALT_FADE: the stick, plus the part the hold had added, which runs out
    a->fade += dt / ALT_FADE_S;
    if (a->fade >= 1.0f || !armed || thr_stick < 0.05f) { a->state = ALT_OFF; return thr_stick; }
    return clampf(thr_stick + a->off * (1.0f - a->fade), 0.0f, 1.0f);
}
