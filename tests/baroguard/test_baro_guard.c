// PC test of src/estimation/baro_guard.c.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "estimation/baro_guard.h"

static baro_guard_t g;
static uint32_t now;

// One reading every 31 ms; the raw bytes carry a count so the order can be checked.
static bool feed(float pa, bool armed)
{
    static uint8_t count;
    baro_reading_t r = { .raw = { ++count }, .rdy = 0xF7, .pa = pa, .temp_c = 25.0f };
    now += 31;
    return baroguard_sample(&g, &r, armed, now);
}

static bool finish(baro_event_t *e)
{
    const uint8_t cfg[4] = { 0x53, 0x20, 0xF7, 0x00 };
    if (baroguard_want_cfg(&g)) baroguard_cfg(&g, cfg, true);
    return baroguard_event(&g, now, 10, 1, e);
}

int main(void)
{
    baro_event_t e;

    // Noise of 3 m (36 Pa) and a slow climb are taken, and nothing is recorded.
    for (int i = 0; i < 200; i++) assert(feed(101000.0f - i * 2.0f + (i % 2 ? 36.0f : 0.0f), true));
    assert(!finish(&e));

    // A 66 m step while armed: refused for as long as it lasts, recorded once.
    memset(&g, 0, sizeof(g));
    for (int i = 0; i < 10; i++) assert(feed(101000.0f, true));
    for (int i = 0; i < 4; i++) { assert(!feed(101800.0f, true)); if (i < 3) assert(!finish(&e)); }
    assert(finish(&e));
    assert(e.n == 8 && e.cfg_ok && e.cfg[0] == 0x53 && e.cfg[2] == 0xF7 && e.i2c_ok == 10 && e.i2c_err == 1);
    for (int i = 0; i < 8; i++) assert(e.pa[i] == (i < 4 ? 101000.0f : 101800.0f));
    for (int i = 1; i < 8; i++) assert(e.raw[i][0] == (uint8_t)(e.raw[i - 1][0] + 1));   // in order
    assert(g.step_armed);
    for (int i = 0; i < 100; i++) assert(!feed(101800.0f, true));
    assert(!finish(&e));
    assert(feed(101000.0f, true));                    // back again: taken, and that step is recorded too
    for (int i = 0; i < 3; i++) feed(101000.0f, true);
    assert(finish(&e) && e.pa[3] == 101800.0f && e.pa[4] == 101000.0f);

    // Disarmed everything is taken, and a new arming starts from where the sensor is.
    for (int i = 0; i < 10; i++) assert(feed(101800.0f, false));
    assert(finish(&e) && !g.step_armed);
    for (int i = 0; i < 10; i++) assert(feed(101800.0f, true));

    // At most BG_MAX_EVENTS per arming.
    memset(&g, 0, sizeof(g));
    unsigned recorded = 0;
    for (int k = 0; k < 20; k++) {
        for (int i = 0; i < 8; i++) feed(k % 2 ? 101800.0f : 101000.0f, true);
        recorded += finish(&e);
    }
    assert(recorded == BG_MAX_EVENTS);

    // The sensor goes silent right after the step, and no registers come: still recorded.
    memset(&g, 0, sizeof(g));
    for (int i = 0; i < 10; i++) feed(101000.0f, true);
    feed(101800.0f, true);
    assert(!baroguard_event(&g, now + 100, 0, 0, &e));
    assert(!baroguard_event(&g, now + 600, 0, 0, &e));
    assert(baroguard_want_cfg(&g));
    assert(baroguard_event(&g, now + 1200, 0, 0, &e) && e.n == 5 && !e.cfg_ok);

    printf("PASS\n");
    return 0;
}
