// Host test of the height help: the real module around a vertical model,
// accel = k * (collective after motor lag - true hover) + push.
#include <math.h>
#include <stdio.h>
#include "estimation/vert_assist.h"

#define DT 0.001f

typedef struct {
    vert_assist_t v;
    bool allowed, running;
    float stick, hover, k, push;          // us, us, m/s^2 per us, m/s^2
    float motor, a, vz, h;
} sim_t;

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static sim_t start(bool allowed)
{
    sim_t s = { .allowed = allowed, .running = true, .stick = VA_HOVER_US, .hover = VA_HOVER_US,
                .k = VA_ACC_PER_US, .motor = VA_HOVER_US, .h = 1.5f };
    s.v.cmd_us = VA_HOVER_US;
    return s;
}

static float run(sim_t *s, float seconds)        // returns the largest change of the correction per step
{
    float jump = 0;
    for (int i = 0; i < (int)(seconds / DT + 0.5f); i++) {
        float before = s->v.out_us;
        float out = vert_assist_step(&s->v, s->allowed, s->running, s->h, s->stick, s->a, DT);
        jump = fmaxf(jump, fabsf(out - before));
        s->motor += DT / (VA_LAG_S + DT) * (s->stick + out - s->motor);
        s->a = s->k * (s->motor - s->hover) + s->push;
        s->vz += s->a * DT;
        s->h += s->vz * DT;
    }
    return jump;
}

static void cancels_a_push(void)
{
    for (float k = 0.6f; k < 1.5f; k += 0.35f) {      // thrust per us 40 % low to 30 % high
        sim_t off = start(false), on = start(true);
        off.k = on.k = k * VA_ACC_PER_US;
        off.hover = on.hover = off.stick = on.stick = VA_HOVER_US;
        run(&off, 1.5f); run(&on, 1.5f);              // engaged by now
        off.push = on.push = 0.4f;
        run(&off, 4); run(&on, 4);
        CHECK(on.v.on, "not engaged");
        CHECK(fabsf(on.a) < 0.02f, "k %.2f: still accelerating %.2f", k, on.a);
        CHECK(on.vz < 0.25f * off.vz, "k %.2f: climbs %.2f m/s, without %.2f", k, on.vz, off.vz);
    }
}

static void the_stick_goes_through(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        sim_t off = start(false), on = start(true);
        off.h = on.h = 3;
        run(&off, 2); run(&on, 2);
        off.stick = on.stick = VA_HOVER_US + dir * 20;
        run(&off, 1.5f); run(&on, 1.5f);
        CHECK(fabsf(on.vz - off.vz) < 0.03f, "dir %d: %.2f m/s, without %.2f", dir, on.vz, off.vz);
        CHECK(fabsf(on.v.out_us) < 2, "dir %d: corrects a commanded change by %.1f us", dir, on.v.out_us);
    }
}

static void stays_off_on_the_ground_and_with_the_motors_off(void)
{
    sim_t s = start(true);
    s.h = 0; s.stick = 1600; s.a = 0;
    for (int i = 0; i < 1000; i++) CHECK(vert_assist_step(&s.v, true, true, 0.5f, 1600, 0, DT) == 0, "on below the engage height");
    for (int i = 0; i < 1000; i++) CHECK(vert_assist_step(&s.v, true, true, 2.0f, 1300, 0, DT) == 0, "on with the throttle down");
    s = start(true);
    s.push = 0.5f;
    run(&s, 2);
    CHECK(s.v.out_us < -10, "no correction to drop: %.1f", s.v.out_us);
    s.running = false;
    run(&s, DT);
    CHECK(s.v.out_us == 0 && !s.v.on, "correction %.1f with the motors off", s.v.out_us);
}

static void released_without_a_step(void)
{
    for (int how = 0; how < 3; how++) {
        sim_t s = start(true);
        s.push = 0.5f;
        run(&s, 3);
        if (how == 0) s.allowed = false;
        if (how == 1) s.stick = VA_RELEASE_US - 10;     // coming down to land
        if (how == 2) s.h = 0.3f, s.vz = 0;
        float jump = run(&s, 0.05f);
        CHECK(!s.v.on, "how %d: still on", how);
        run(&s, VA_FADE_S);
        CHECK(s.v.out_us == 0, "how %d: %.1f us left", how, s.v.out_us);
        CHECK(jump < 0.1f, "how %d: step of %.2f us", how, jump);
    }
}

static void not_on_a_spike(void)
{
    sim_t s = start(true);
    for (int i = 0; i < 5000; i++) {                      // above the engage height 0.9 s at a time
        float height = i % 1000 < 900 ? 1.0f : 0.6f;
        CHECK(vert_assist_step(&s.v, true, true, height, VA_HOVER_US, 0, DT) == 0 && !s.v.on, "on after %d ms", i);
        if (fails) return;
    }
}

static void limited(void)
{
    sim_t s = start(true);
    s.push = 5;
    run(&s, 3);
    CHECK(s.v.out_us == -VA_MAX_US, "%.1f", s.v.out_us);
}

int main(void)
{
    cancels_a_push();
    the_stick_goes_through();
    stays_off_on_the_ground_and_with_the_motors_off();
    released_without_a_step();
    not_on_a_spike();
    limited();
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
