#include "vert_assist.h"
#include <math.h>

float vert_assist_step(vert_assist_t *v, bool allowed, bool running, float height_m,
                       float climb, float stick_us, float accel_up, float dt)
{
    if (!running) {                     // motors off: nothing to hand back
        *v = (vert_assist_t){ .cmd_us = stick_us };
        return 0;
    }
    // What the motors are doing now, from what was commanded.
    v->cmd_us += dt / (VA_LAG_S + dt) * (stick_us + v->out_us - v->cmd_us);

    float damp = fminf(fmaxf(VA_DAMP_US * climb, -VA_DAMP_MAX_US), VA_DAMP_MAX_US);
    v->above_s = height_m > VA_ENGAGE_M ? fminf(v->above_s + dt, VA_ENGAGE_S) : 0;
    if (!v->on && allowed && v->above_s >= VA_ENGAGE_S && stick_us > VA_ENGAGE_US) {
        v->on = true;
        // Start at the correction that is on now (zero, or a fading one): no step in thrust.
        // The damping comes in as this estimate settles.
        v->unexpected = -VA_ACC_PER_US * (v->out_us + damp);
    } else if (v->on && (!allowed || height_m < VA_RELEASE_M || stick_us < VA_RELEASE_US)) {
        v->on = false;
        v->fade_us_s = fabsf(v->out_us) / VA_FADE_S;
    }

    if (v->on) {
        float expected = VA_ACC_PER_US * (v->cmd_us - VA_HOVER_US);
        float alpha = dt / (dt + 1.0f / (6.2831853f * VA_EST_HZ));
        v->unexpected += alpha * ((accel_up - expected) - v->unexpected);
        v->out_us = fminf(fmaxf(-v->unexpected / VA_ACC_PER_US - damp, -VA_MAX_US), VA_MAX_US);
    } else {
        float step = v->fade_us_s * dt;
        v->out_us = fabsf(v->out_us) <= step ? 0 : v->out_us - copysignf(step, v->out_us);
    }
    return v->out_us;
}
