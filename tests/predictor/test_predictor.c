// Host test of the delay predictor in src/controller.c: the real controller around a pitch model,
// d(rate)/dt = K * (motor differential after dead time and lag) + push, with the slower pitch
// delay fitted to flight 42.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "controller.h"

#define DT      0.001f
#define DEG     57.29578f
#define K       297.0f                    // rad/s^2 per unit of pitch command
#define LAG     0.030f
#define HIST    200

typedef struct {
    controller_t c;
    ctrl_sticks_t s;
    ctrl_out_t out;
    float angle, rate, motor;             // rad, rad/s, pitch command as the motors deliver it
    float trim;                           // pitch command needed to hold still
    float hist[HIST];
    int dead, n;                          // dead time, ms
} sim_t;

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static float applied_pitch(const float m[4]) { return 0.25f * (m[0] - m[1] - m[2] + m[3]); }

static void start(sim_t *m, bool predictor, int dead_ms, float trim)
{
    *m = (sim_t){ .dead = dead_ms, .trim = trim };
    controller_init(&m->c, 1000);
    m->c.axes = CTRL_PITCH;
    m->s.throttle = 0.45f;
    m->s.predictor = predictor;
    m->s.motors_running = true;
}

static void step(sim_t *m)
{
    float gyro[3] = { 0, m->rate * DEG, 0 };
    controller_update(&m->c, 0, m->angle * DEG, 0, gyro, &m->s, true, DT, &m->out);
    float u = m->hist[(m->n + HIST - m->dead) % HIST];
    m->hist[m->n++ % HIST] = applied_pitch(m->out.motor);
    m->angle += m->rate * DT;
    m->rate += K * (m->motor - m->trim) * DT;
    m->motor += DT / LAG * (u - m->motor);
}

static void run(sim_t *m, float seconds) { for (int i = 0; i < (int)(seconds / DT); i++) step(m); }

// 10 deg nose up and hold, with a centre of gravity offset of 20 us.
static void move(bool predictor, int dead_ms, float max_over_deg)
{
    sim_t m; start(&m, predictor, dead_ms, 0.020f);
    run(&m, 6);
    m.s.pitch = 10.0f / 30.0f;
    float peak = 0;
    for (int i = 0; i < 3000; i++) { step(&m); peak = fmaxf(peak, m.angle * DEG); }
    run(&m, 5);
    CHECK(peak - 10 < max_over_deg, "predictor %d dead %d: %.2f deg past", predictor, dead_ms, peak - 10);
    CHECK(fabsf(m.angle * DEG - 10) < 0.2f, "predictor %d dead %d: ends at %.2f deg", predictor, dead_ms, m.angle * DEG);
    CHECK(fabsf(m.out.integ[1] - 0.020f) < 0.002f, "integrator %.4f, offset is 0.020", m.out.integ[1]);
    // Steady state: the offset is not predicted as rotation.
    if (predictor) CHECK(fabsf(m.c.pred_motor[1]) < 0.001f, "predicted motor state %.4f at rest", m.c.pred_motor[1]);
}

static void follows_the_command_left_by_the_mixer(void)
{
    sim_t m; start(&m, true, 36, 0);
    m.s.pitch = 1;
    float alpha = DT / (0.030f + DT), biggest_cut = 0;
    for (int i = 0; i < 300; i++) {
        float before = m.c.pred_motor[1], trim_applied;
        float gyro[3] = { 0, -600, 0 };   // more correction than fits between idle and the ceiling
        controller_update(&m.c, 0, -30, 0, gyro, &m.s, false, DT, &m.out);
        trim_applied = m.c.pred_trim[1];
        float want = before + alpha * (applied_pitch(m.out.motor) - trim_applied - before);
        CHECK(fabsf(m.c.pred_motor[1] - want) < 1e-6f, "step %d: %.6f, expected %.6f", i, m.c.pred_motor[1], want);
        biggest_cut = fmaxf(biggest_cut, m.out.torque[1] - applied_pitch(m.out.motor));
        if (fails) return;
    }
    CHECK(biggest_cut > 0.001f, "the mixer never limited the command: %.4f", biggest_cut);
}

static void empty_while_the_motors_are_off(void)
{
    sim_t m; start(&m, true, 36, 0);
    m.s.motors_running = false;
    m.s.pitch = 1;
    run(&m, 0.5f);
    CHECK(m.c.pred_motor[1] == 0 && m.c.pred_trim[1] == 0, "state %.4f", m.c.pred_motor[1]);
}

static void switch_off_is_the_old_controller(void)
{
    sim_t a, b; start(&a, false, 36, 0.02f); start(&b, false, 36, 0.02f);
    b.s.motors_running = false;           // no predictor history at all
    a.s.pitch = b.s.pitch = 0.3f;
    for (int i = 0; i < 2000; i++) {
        float gyro[3] = { 0, 10 * sinf(i * 0.01f), 0 };
        controller_update(&a.c, 0, 0, 0, gyro, &a.s, true, DT, &a.out);
        controller_update(&b.c, 0, 0, 0, gyro, &b.s, true, DT, &b.out);
        CHECK(a.out.torque[1] == b.out.torque[1], "step %d: history changes the output", i);
        if (fails) return;
    }
}

static void more_integrator_room(void)
{
    for (int p = 0; p <= 1; p++) {
        sim_t m; start(&m, p, 36, 0);
        float gyro[3] = { 0 };
        for (int i = 0; i < 20000; i++) controller_update(&m.c, 0, -2, 0, gyro, &m.s, true, DT, &m.out);
        CHECK(fabsf(m.out.integ[1] - (p ? 0.07f : 0.05f)) < 1e-6f, "predictor %d: limit %.3f", p, m.out.integ[1]);
    }
}

int main(void)
{
    move(false, 36, 1.5f);
    move(true, 36, 1.5f);                 // lag + dead time 66 ms, as fitted on pitch
    move(true, 18, 1.5f);                 // 48 ms, the design figure
    move(true, 60, 4.0f);                 // 90 ms
    follows_the_command_left_by_the_mixer();
    empty_while_the_motors_are_off();
    switch_off_is_the_old_controller();
    more_integrator_room();
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
