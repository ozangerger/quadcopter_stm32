// Host test of the heading hold in src/controller.c: the real controller around a simple yaw model,
// d(rate)/dt = K * (yaw torque 48 ms ago - torque needed to hold), K from docs/control.md.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "controller.h"

#define DT     0.001f
#define DELAY  48
#define HOVER  0.42f                      // stick throttle of a hover, about 1510 us

typedef struct {
    controller_t c;
    ctrl_sticks_t s;
    ctrl_out_t out;
    double heading;                       // true heading, deg, not wrapped
    float rate;                           // rad/s
    float k, need;                        // yaw authority and the torque that holds the heading
    float hist[DELAY];
    int n;
} sim_t;

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static float wrap180(double a) { return (float)remainder(a, 360.0); }
static float ref_err(const sim_t *m) { return wrap180(m->c.yaw_ref * 57.29578f - m->heading); }

static void start(sim_t *m, float heading_deg)
{
    *m = (sim_t){ .heading = heading_deg, .k = 30.0f, .need = 0.10f };
    controller_init(&m->c, 1000);
    m->s.throttle = m->s.throttle_ref = HOVER;
    for (int i = 0; i < DELAY; i++) m->hist[i] = m->need;
}

static void step(sim_t *m)
{
    float gyro[3] = { 0, 0, m->rate * 57.29578f };
    bool flying = m->s.throttle > 0.3f;
    controller_update(&m->c, 0, 0, wrap180(m->heading), gyro, &m->s, flying, DT, &m->out);
    float u = m->hist[m->n % DELAY];
    m->hist[m->n++ % DELAY] = m->out.torque[2];
    if (flying) {
        m->rate += m->k * (u - m->need) * DT;
        m->heading += m->rate * DT * 57.29578;
    }
}

static void run(sim_t *m, float seconds) { for (int i = 0; i < (int)(seconds / DT); i++) step(m); }

static void holds_against_a_disturbance(void)
{
    sim_t m; start(&m, 30);
    run(&m, 2);
    m.need = 0.13f;                       // 30 us more torque needed, as when the thrust changes
    float worst = 0;
    for (int i = 0; i < 30000; i++) { step(&m); worst = fmaxf(worst, fabsf(wrap180(m.heading - 30))); }
    CHECK(worst < 30, "worst %.1f deg", worst);
    CHECK(fabsf(wrap180(m.heading - 30)) < 2, "ends %.1f deg off", wrap180(m.heading - 30));
}

static void returns_the_short_way_across_the_wrap(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        sim_t m; start(&m, dir * 178.0f);
        run(&m, 2);
        m.heading += dir * 10.0;          // bumped across +-180
        step(&m);
        CHECK(m.out.rate_sp[2] * dir < 0, "dir %d: turns the long way, sp %.2f", dir, m.out.rate_sp[2]);
        double most = 0;
        for (int i = 0; i < 15000; i++) { step(&m); most = fmax(most, fabs(m.heading - dir * 178.0)); }
        CHECK(most < 30, "dir %d: went %.0f deg away", dir, most);
        CHECK(fabs(m.heading - dir * 178.0) < 2, "dir %d: ends at %.1f", dir, m.heading);
    }
}

static void full_turns_with_the_stick(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        sim_t m; start(&m, 100);
        run(&m, 1);
        m.s.yaw = (float)dir;             // full stick for 9 s: more than two turns
        float ahead = 0;
        for (int i = 0; i < 9000; i++) {
            step(&m);
            CHECK(!(i > 100 && m.out.rate_sp[2] * dir <= 0), "dir %d: command reversed at %.1f s", dir, i * DT);
            ahead = fmaxf(ahead, fabsf(ref_err(&m)));
            if (fails) return;
        }
        CHECK(fabs(m.heading - 100) > 540, "dir %d: only turned %.0f deg", dir, m.heading - 100);
        CHECK(ahead <= 30.5f, "dir %d: reference %.0f deg ahead", dir, ahead);
        m.s.yaw = 0;
        double at_release = m.heading, peak = 0;
        for (int i = 0; i < 12000; i++) { step(&m); peak = fmax(peak, dir * (m.heading - at_release)); }
        double settled = dir * (m.heading - at_release);
        printf("  full stick %+d: released at %+.0f deg, settled %.0f deg further, peak %.0f\n", dir, at_release - 100, settled, peak);
        CHECK(settled >= 0 && settled < 70, "dir %d: settles %.0f deg after release", dir, settled);
        // The turn rate lags the command, so a left turn (the side with more torque) overshoots a little.
        CHECK(peak - settled < 15, "dir %d: swings back %.0f deg", dir, peak - settled);
        CHECK(fabsf(ref_err(&m)) < 2, "dir %d: not on the reference, %.1f deg", dir, ref_err(&m));
    }
}

static void weak_yaw_does_not_run_the_reference_away(void)
{
    sim_t m; start(&m, 0);
    m.k = 6.0f;                           // a fifth of the authority
    run(&m, 1);
    m.s.yaw = 1;
    for (int i = 0; i < 6000; i++) { step(&m); CHECK(fabsf(ref_err(&m)) <= 30.5f, "ahead %.0f", ref_err(&m)); if (fails) return; }
}

static void a_big_knock_is_undone_in_full(void)
{
    sim_t m; start(&m, -40);
    run(&m, 1);
    m.heading += 70;
    run(&m, 20);
    CHECK(fabs(m.heading + 40) < 2, "ends at %.1f, not -40", m.heading);
}

static void turned_past_the_limit_drags_the_reference(void)
{
    sim_t m; start(&m, 0);
    run(&m, 1);
    m.heading += 150;
    step(&m);
    CHECK(fabsf(ref_err(&m)) <= 90.5f && ref_err(&m) < 0, "err %.0f", ref_err(&m));
}

static void on_the_ground_nothing_is_held(void)
{
    sim_t m; start(&m, 0);
    m.s.throttle = m.s.throttle_ref = 0.1f;          // idle
    for (int i = 0; i < 2000; i++) {                 // turned by hand
        m.heading += 0.06;
        step(&m);
        CHECK(m.out.rate_sp[2] == 0, "commands %.2f on the ground", m.out.rate_sp[2]);
        if (fails) return;
    }
    m.s.throttle = m.s.throttle_ref = HOVER;         // lift off at 120 deg
    run(&m, 5);
    CHECK(fabs(m.heading - 120) < 3, "holds %.0f, lifted off at 120", m.heading);
}

int main(void)
{
    holds_against_a_disturbance();
    returns_the_short_way_across_the_wrap();
    full_turns_with_the_stick();
    weak_yaw_does_not_run_the_reference_away();
    a_big_knock_is_undone_in_full();
    turned_past_the_limit_drags_the_reference();
    on_the_ground_nothing_is_held();
    printf(fails ? "FAIL: %d\n" : "PASS\n", fails);
    return fails != 0;
}
