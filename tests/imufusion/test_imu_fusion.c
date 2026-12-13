// PC test of the two-IMU health checks and fallback, and of the level calibration over both.
#include "cal_manager.h"
#include "console.h"
#include "estimation/gyro_cal.h"
#include "estimation/imu_fusion.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void console_printf(const char *fmt, ...) { (void)fmt; }
bool ibus_link_ok(const ibus_state_t *s, uint32_t now) { (void)s; (void)now; return true; }

static int checks;
#define CHECK(x) do { checks++; if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
#define NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))

static unsigned tick;
static float noise_lsb(void) { return (float)(rand() % 5 - 2); }

// A healthy IMU at rest: gyro about zero, 1 g along -z, a few LSB of noise.
static imuf_in_t rest(void)
{
    imuf_in_t in = { .got = true, .fresh = true, .calibrated = true };
    for (int k = 0; k < 6; k++) in.raw[k] = (int16_t)noise_lsb();
    in.raw[5] = (int16_t)(-2048 + noise_lsb());
    for (int k = 0; k < 3; k++) { in.gyro[k] = in.raw[k] / 16.4f; in.accel[k] = in.raw[3 + k] / 2048.0f; }
    return in;
}

typedef void (*mod_t)(imuf_in_t *);
static float g[3], a[3];

// n ticks with `mod` applied to IMU `bad` (-1: none). Returns the last mask.
static unsigned run(imuf_t *f, int n, int bad, mod_t mod, bool armed)
{
    unsigned m = 0;
    for (int t = 0; t < n; t++, tick++) {
        imuf_in_t in[2] = { rest(), rest() };
        if (bad >= 0) mod(&in[bad]);
        m = imuf_step(f, in, armed, g, a);
    }
    return m;
}

static void no_reply(imuf_in_t *x) { x->got = false; }
static void frozen(imuf_in_t *x) { for (int k = 0; k < 6; k++) x->raw[k] = 7; x->gyro[0] = 50; }
static void marker(imuf_in_t *x) { for (int k = 0; k < 6; k++) x->raw[k] = INT16_MIN; x->gyro[0] = -2000; }
static void zeros(imuf_in_t *x) { memset(x->raw, 0, sizeof(x->raw)); x->accel[2] = 0; }
static void ones(imuf_in_t *x) { for (int k = 0; k < 6; k++) x->raw[k] = -1; }
static void stale(imuf_in_t *x) { x->fresh = false; }
static void offset(imuf_in_t *x) { x->gyro[0] += 40; }
static void wild(imuf_in_t *x) { x->gyro[0] += 40 + (rand() % 41 - 20); }
static void heavy(imuf_in_t *x) { x->accel[2] -= 0.8f; }
static void uncal(imuf_in_t *x) { x->calibrated = false; }

static const bool BOTH[2] = { true, true };

static void test_fusion(void)
{
    imuf_t f;

    // Both healthy: the mean, IMU2 turned into IMU1's axes first.
    imuf_init(&f, BOTH);
    imuf_in_t in[2] = { rest(), rest() };
    in[0].gyro[0] = 0; in[0].gyro[1] = 0; in[0].gyro[2] = 100;
    memcpy(in[1].gyro, in[0].gyro, sizeof(in[0].gyro));
    in[0].accel[0] = in[1].accel[0] = 0; in[0].accel[1] = in[1].accel[1] = 0;
    in[0].accel[2] = in[1].accel[2] = -1;
    CHECK(imuf_step(&f, in, false, g, a) == 3);
    float r2[3], z[3] = { 0, 0, 100 };
    imuf_align(1, z, r2);
    NEAR(g[1], r2[1] / 2, 1e-4f);
    NEAR(g[1], 0.66f, 0.01f);                       // 100 dps of yaw seen through the solder angle
    NEAR(a[1], -0.0066f, 0.0002f);

    // Each way an IMU can stop working, for either of the two.
    const struct { mod_t mod; imuf_health_t health; int latch; } faults[] = {
        { no_reply, IMUF_NO_REPLY, IMUF_NO_REPLY_TICKS }, { marker, IMUF_BAD_DATA, IMUF_BAD_TICKS },
        { zeros, IMUF_BAD_DATA, IMUF_BAD_TICKS }, { ones, IMUF_BAD_DATA, IMUF_BAD_TICKS },
        { frozen, IMUF_FROZEN, IMUF_FROZEN_TICKS + 1 }, { stale, IMUF_STALE, IMUF_STALE_TICKS },
    };
    for (unsigned k = 0; k < sizeof(faults) / sizeof(faults[0]); k++) {
        for (int bad = 0; bad < 2; bad++) {
            imuf_init(&f, BOTH);
            CHECK(run(&f, 500, -1, NULL, true) == 3);
            CHECK(run(&f, faults[k].latch - 1, bad, faults[k].mod, true) != 0);
            CHECK(imuf_health(&f, bad) == IMUF_OK);
            CHECK(run(&f, 1, bad, faults[k].mod, true) == (2u >> bad));
            CHECK(imuf_health(&f, bad) == faults[k].health && imuf_health(&f, 1 - bad) == IMUF_OK);
            CHECK(fabsf(g[0]) < 1 && a[2] < -0.9f);             // nothing of the bad one gets through
            CHECK(run(&f, 3000, -1, NULL, true) == (2u >> bad)); // stays out in flight
            CHECK(run(&f, IMUF_RECOVER_TICKS + 5, -1, NULL, false) == 3);
        }
    }

    // Bad samples are left out at once; a short burst is not a fault.
    imuf_init(&f, BOTH);
    run(&f, 100, -1, NULL, true);
    CHECK(run(&f, 1, 0, marker, true) == 2);
    CHECK(run(&f, 1, -1, NULL, true) == 3);
    CHECK(run(&f, 1, 1, no_reply, true) == 1);
    CHECK(run(&f, 2, 0, stale, true) == 3);         // one or two stale reads are normal
    CHECK(run(&f, 1, 0, stale, true) == 2);
    CHECK(run(&f, 1, -1, NULL, true) == 3);

    // Only one present, either of them.
    for (int only = 0; only < 2; only++) {
        bool present[2] = { only == 0, only == 1 };
        imuf_init(&f, present);
        CHECK(run(&f, 100, -1, NULL, false) == (1u << only));
        CHECK(imuf_health(&f, 1 - only) == IMUF_ABSENT);
    }

    // None left.
    imuf_init(&f, BOTH);
    run(&f, 100, -1, NULL, true);
    for (int t = 0; t < 30; t++) {
        imuf_in_t dead[2] = { rest(), rest() };
        dead[0].got = dead[1].got = false;
        CHECK(imuf_step(&f, dead, true, g, a) == 0);
    }

    // No gyro bias yet: not used, but still watched.
    imuf_init(&f, BOTH);
    CHECK(run(&f, 100, 0, uncal, false) == 2);
    CHECK(imuf_health(&f, 0) == IMUF_OK);

    // Disagreement. On the ground the one reading about zero is right.
    for (int bad = 0; bad < 2; bad++) {
        imuf_init(&f, BOTH);
        run(&f, 500, -1, NULL, false);
        CHECK(run(&f, 150, bad, offset, false) == 3);
        CHECK(run(&f, 400, bad, offset, false) == (2u >> bad));
        CHECK(imuf_health(&f, bad) == IMUF_DISAGREES);
        CHECK(run(&f, IMUF_RECOVER_TICKS + 500, -1, NULL, false) == 3);     // taken back once they agree
    }
    // In flight the much noisier one is dropped.
    for (int bad = 0; bad < 2; bad++) {
        imuf_init(&f, BOTH);
        run(&f, 500, -1, NULL, true);
        CHECK(run(&f, 600, bad, wild, true) == (2u >> bad));
        CHECK(imuf_health(&f, bad) == IMUF_DISAGREES);
        CHECK(run(&f, 3000, -1, NULL, true) == (2u >> bad));
    }
    // Nothing to tell them apart in flight: IMU1 is kept, whichever moved.
    imuf_init(&f, BOTH);
    run(&f, 500, -1, NULL, true);
    CHECK(run(&f, 600, 0, offset, true) == 1);
    CHECK(imuf_health(&f, 1) == IMUF_DISAGREES);
    // The one judged wrong is still used if the other stops working.
    CHECK(run(&f, 10, 0, no_reply, true) == 2);
    // Accelerometer: the one further from 1 g is dropped.
    for (int bad = 0; bad < 2; bad++) {
        imuf_init(&f, BOTH);
        run(&f, 500, -1, NULL, true);
        run(&f, 1500, bad, heavy, true);
        CHECK(imuf_health(&f, bad) == IMUF_DISAGREES);
    }
    // A knock does not count.
    imuf_init(&f, BOTH);
    run(&f, 500, -1, NULL, true);
    run(&f, 100, 0, offset, true);
    CHECK(run(&f, 500, -1, NULL, true) == 3);
}

// ---- calibration manager ----

static icm_sample_t still(float roll_deg)
{
    icm_sample_t s = { .fresh = true };
    float r = roll_deg * 0.017453293f;
    s.accel_g[1] = -sinf(r);
    s.accel_g[2] = -cosf(r);
    return s;
}

static void test_cal(void)
{
    const bool both[2] = { true, true };
    float roll, pitch;
    ibus_state_t rc = { 0 };
    uint32_t now = 0;

    cal_boot_start(both);
    icm_sample_t s = still(0);
    for (int t = 0; t < GYROCAL_SAMPLES; t++) { cal_feed(0, &s); cal_feed(1, &s); }
    CHECK(!cal_busy() && cal_gyro_ready(0) && cal_gyro_ready(1));

    // SwC: up, then down = gyro + level.
#define SWC(us) do { rc.ch[5] = (us); rc.ch[2] = 1000; cal_rc_update(&rc, now); now += 600; cal_rc_update(&rc, now); } while (0)
    SWC(1000); SWC(2000);
    CHECK(cal_busy());
    icm_sample_t s1 = still(1.0f), s2 = still(2.0f);
    for (int t = 0; t < GYROCAL_SAMPLES; t++) { cal_feed(0, &s1); cal_feed(1, &s2); }
    cal_level_trim(&roll, &pitch);
    NEAR(roll, 1.5f, 0.01f);                        // the mean of the two

    // One IMU fails during the calibration: the other still finishes it.
    for (int bad = 0; bad < 2; bad++) {
        SWC(1000); SWC(2000);
        CHECK(cal_busy());
        icm_sample_t ok = still(3.0f + bad);
        for (int t = 0; t < GYROCAL_SAMPLES; t++) cal_feed(1 - bad, &ok);
        CHECK(cal_busy());
        cal_abort(bad);
        CHECK(!cal_busy());
        cal_level_trim(&roll, &pitch);
        NEAR(roll, 3.0f + bad, 0.01f);
    }

    // At boot an IMU that never settles must not hold the other one up for ever.
    for (int bad = 0; bad < 2; bad++) {
        cal_boot_start(both);
        icm_sample_t ok = still(0), shaky = still(0);
        for (int t = 0; t < 10 * GYROCAL_SAMPLES && cal_busy(); t++) {
            shaky.gyro_dps[0] = (t & 1) ? 20.0f : -20.0f;
            cal_feed(bad, &shaky);
            cal_feed(1 - bad, &ok);
        }
        CHECK(!cal_busy() && cal_gyro_ready(1 - bad) && !cal_gyro_ready(bad));
    }
}

int main(void)
{
    test_fusion();
    test_cal();
    printf("PASS (%d checks)\n", checks);
    return 0;
}
