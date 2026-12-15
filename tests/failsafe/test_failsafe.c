// Host test of the link-loss descent: the real module around a vertical model with a floor,
// accel = k * (collective after motor lag - true hover). The climb rate it sees lags by 0.3 s.
#include <math.h>
#include <stdio.h>
#include "failsafe.h"

#define DT 0.001f
#define K  0.0265f

typedef struct {
    failsafe_t f;
    fs_in_t in;
    float hover, motor, v, h;
    float t, top, touch_t, touch_v, off_t;  // highest point, touchdown time and speed, motors off
    fs_out_t out;
} sim_t;

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static sim_t start(float h, float hover)
{
    sim_t s = { .hover = hover, .motor = hover, .h = h, .top = h, .touch_t = -1, .off_t = -1 };
    s.in = (fs_in_t){ .armed = true, .running = true, .allowed = true, .link_ok = true, .sw_down = true,
                      .stick_us = hover, .height_ok = true };
    for (int i = 0; i < 20000; i++) failsafe_step(&s.f, &s.in, DT);    // flying
    return s;
}

static void run(sim_t *s, float seconds)
{
    for (int i = 0; i < (int)(seconds / DT + 0.5f) && s->out != FS_STOP; i++) {
        s->out = failsafe_step(&s->f, &s->in, DT);
        s->t += DT;
        float cmd = s->out == FS_AUTO ? s->f.thr_us : s->out == FS_STOP ? 1150 : s->in.stick_us;
        if (s->out == FS_STOP) s->off_t = s->t;
        s->motor += DT / (0.05f + DT) * (cmd - s->motor);
        s->v += K * (s->motor - s->hover) * DT;
        s->h += s->v * DT;
        if (s->h <= 0) {
            if (s->touch_t < 0 && s->v < -0.05f) { s->touch_t = s->t; s->touch_v = -s->v; }
            s->h = 0;
            if (s->v < 0) s->v = 0;
        }
        s->top = fmaxf(s->top, s->h);
        s->in.climb += DT / (0.3f + DT) * (s->v - s->in.climb);
    }
}

static void comes_down_and_stops(void)
{
    for (float hover = 1480; hover <= 1600; hover += 60) {
        for (float h = 1.0f; h <= 4.0f; h += 1.5f) {
            sim_t s = start(h, hover);
            s.in.link_ok = false;
            run(&s, 45);
            CHECK(s.out == FS_STOP, "hover %.0f from %.1f m: still running", hover, h);
            CHECK(s.touch_t > 0 && s.off_t > s.touch_t, "hover %.0f from %.1f m: motors off at %.1f m", hover, h, s.h);
            CHECK(s.touch_v < 1.0f, "hover %.0f from %.1f m: touchdown at %.2f m/s", hover, h, s.touch_v);
            CHECK(s.off_t - s.touch_t < 5, "hover %.0f from %.1f m: %.1f s on the ground", hover, h, s.off_t - s.touch_t);
            CHECK(s.top < h + 0.5f, "hover %.0f from %.1f m: climbed to %.1f m", hover, h, s.top);
        }
    }
}

static void not_thrown_by_the_stick_at_the_loss(void)
{
    for (float off = -60; off <= 60; off += 120) {              // climbing or coming down just then
        sim_t s = start(2.5f, 1540);
        s.in.stick_us = 1540 + off;
        for (int i = 0; i < 700; i++) failsafe_step(&s.f, &s.in, DT);
        s.in.link_ok = false;
        run(&s, 45);
        CHECK(s.out == FS_STOP && s.touch_v < 1.0f && s.top < 3.0f, "stick %+.0f us: touchdown %.2f m/s, top %.1f m",
              off, s.touch_v, s.top);
    }
}

static void starts_from_the_stick(void)
{
    sim_t s = start(2, 1540);
    s.in.link_ok = false;
    CHECK(failsafe_step(&s.f, &s.in, DT) == FS_AUTO, "no descent");
    CHECK(fabsf(s.f.thr_us - 1540) < 1, "%.1f us", s.f.thr_us);
}

static void stops_at_once_when_not_flying(void)
{
    for (int how = 0; how < 4; how++) {
        sim_t s = start(0, 1540);
        if (how == 0) s.in.running = false;                     // stick at the bottom
        if (how == 1) s.in.stick_us = 1300;                     // on the ground, low throttle
        if (how == 2) s.in.allowed = false;                     // rig mode
        if (how == 3) s.in.armed = false;
        for (int i = 0; i < 3000; i++) failsafe_step(&s.f, &s.in, DT);
        s.in.link_ok = false;
        CHECK(failsafe_step(&s.f, &s.in, DT) == FS_PILOT, "how %d: descends", how);
    }
}

static void a_dropout_hands_back(void)
{
    sim_t s = start(3, 1540);
    s.in.link_ok = false;
    run(&s, 0.3f);
    s.in.link_ok = true;
    run(&s, FS_RETAKE_S + 0.05f);
    CHECK(s.out == FS_PILOT && s.f.state == FS_IDLE, "not handed back");
}

static void a_restarted_transmitter_does_not_stop_it(void)
{
    sim_t s = start(3, 1540);
    s.in.link_ok = false;
    run(&s, 1);
    s.in.link_ok = true;                                        // back with SwA up, stick low
    s.in.sw_down = false, s.in.sw_up = true, s.in.stick_us = 1150;
    run(&s, 1);
    CHECK(s.out == FS_AUTO, "stopped or handed back");
    s.in.sw_down = true, s.in.sw_up = false;                    // armed position, stick still low
    run(&s, 1);
    CHECK(s.out == FS_AUTO, "handed back with the stick low");
    s.in.sw_down = false, s.in.sw_up = true;                    // and up again: the pilot's stop
    run(&s, DT);
    CHECK(s.out == FS_STOP, "SwA does not stop it");
}

static void ends_without_a_height(void)
{
    sim_t s = start(1.5f, 1540);
    s.in.height_ok = false;
    s.in.link_ok = false;
    run(&s, 45);
    CHECK(s.out == FS_STOP && s.off_t < FS_BLIND_S + 3, "off at %.1f s", s.off_t);
}

static void ends_whatever_the_estimate_says(void)
{
    for (float climb = -1.0f; climb <= 1.0f; climb += 2.0f) {   // stuck estimate, up or down
        failsafe_t f = { 0 };
        fs_in_t in = { .armed = true, .running = true, .allowed = true, .link_ok = true, .stick_us = 1540,
                       .height_ok = true };
        for (int i = 0; i < 2000; i++) failsafe_step(&f, &in, DT);
        in.link_ok = false;
        in.climb = climb;
        float t = 0;
        fs_out_t out = FS_AUTO;
        while (out != FS_STOP && t < 60) { out = failsafe_step(&f, &in, DT); t += DT; }
        CHECK(t < FS_TIMEOUT_S + 3, "climb %.0f: still on after %.0f s", climb, t);
    }
}

int main(void)
{
    comes_down_and_stops();
    not_thrown_by_the_stick_at_the_loss();
    starts_from_the_stick();
    stops_at_once_when_not_flying();
    a_dropout_hands_back();
    a_restarted_transmitter_does_not_stop_it();
    ends_without_a_height();
    ends_whatever_the_estimate_says();
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
