#include "failsafe.h"
#include <math.h>

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

static fs_out_t stop(failsafe_t *f, const char *why)
{
    *f = (failsafe_t){ .why = why };
    return FS_STOP;
}

fs_out_t failsafe_step(failsafe_t *f, const fs_in_t *in, float dt)
{
    if (!in->armed) {
        *f = (failsafe_t){ 0 };
        return FS_PILOT;
    }
    if (f->state == FS_IDLE) {
        if (in->link_ok) {
            f->stick_f += dt / (FS_STICK_TAU_S + dt) * (in->stick_us - f->stick_f);
            if (in->running && in->stick_us >= FS_ENTER_US)
                f->hover_dev += dt / (FS_HOVER_TAU_S + dt) * (in->stick_us - FS_HOVER_US - f->hover_dev);
            return FS_PILOT;
        }
        if (!in->allowed || !in->running || f->stick_f < FS_ENTER_US) return FS_PILOT;
        float from = clampf(f->stick_f, FS_MIN_US, FS_MAX_US);
        // The integrator starts at what the pilot has been hovering with.
        float dev = clampf(f->hover_dev, -FS_HOVER_DEV_US, FS_HOVER_DEV_US);
        *f = (failsafe_t){ .state = FS_DESCEND, .stick_f = f->stick_f, .hover_dev = dev, .integ = dev,
                           .start_us = from, .thr_us = from };
    }

    f->t += dt;
    // The pilot, once the link is back. A transmitter that restarts comes back with SwA up:
    // that alone must not stop the motors, only SwA put down and then up.
    if (in->link_ok) {
        if (in->sw_down) f->sw_seen_down = true;
        if (in->sw_up && f->sw_seen_down) return stop(f, "SwA");
        f->back_s = in->sw_down && in->stick_us >= FS_ENTER_US ? f->back_s + dt : 0;
        if (f->back_s >= FS_RETAKE_S) {
            *f = (failsafe_t){ .stick_f = in->stick_us, .hover_dev = f->hover_dev };
            return FS_PILOT;
        }
    } else {
        f->back_s = 0;
    }

    float err = -FS_VDOWN_MPS - in->climb;
    if (f->state == FS_DESCEND) {
        float u = FS_BLIND_US + f->hover_dev;
        if (in->height_ok) {
            f->integ = clampf(f->integ + FS_KI_US * err * dt, -FS_I_MAX_US, FS_I_MAX_US);
            u = FS_HOVER_US + FS_KV_US * err + f->integ;
        }
        float blend = fminf(f->t / FS_BLEND_S, 1.0f);
        f->thr_us = f->start_us + (clampf(u, FS_MIN_US, FS_MAX_US) - f->start_us) * blend;
        f->stall_s = in->height_ok && f->t > FS_GRACE_S && in->climb > -FS_STALL_MPS ? f->stall_s + dt : 0;
        if (f->stall_s >= FS_STALL_S || f->t >= FS_TIMEOUT_S || (!in->height_ok && f->t >= FS_BLIND_S)) {
            f->state = FS_LANDING;
            f->sink_s = 0;
        }
    } else {
        f->thr_us -= FS_RAMP_US_S * dt;
        f->sink_s = in->height_ok && f->t < FS_TIMEOUT_S && in->climb < -FS_SINK_MPS ? f->sink_s + dt : 0;
        if (f->sink_s >= FS_SINK_S) {           // still in the air: carry on from this thrust
            f->state = FS_DESCEND;
            f->integ = clampf(f->thr_us - FS_HOVER_US - FS_KV_US * err, -FS_I_MAX_US, FS_I_MAX_US);
            f->start_us = f->thr_us;
            f->stall_s = 0;
        } else if (f->thr_us <= FS_MIN_US) {
            return stop(f, "link lost, descended");
        }
    }
    return FS_AUTO;
}
