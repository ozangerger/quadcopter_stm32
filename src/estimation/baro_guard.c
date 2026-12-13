#include "baro_guard.h"
#include <math.h>
#include <string.h>

static void go(baro_guard_t *g, int state, uint32_t now_ms)
{
    g->state = state;
    g->since = now_ms;
}

static void append(baro_event_t *e, const baro_reading_t *r)
{
    memcpy(e->raw[e->n], r->raw, sizeof(r->raw));
    e->rdy[e->n] = r->rdy;
    e->pa[e->n] = r->pa;
    e->n++;
}

bool baroguard_sample(baro_guard_t *g, const baro_reading_t *r, bool armed, uint32_t now_ms)
{
    if (armed && !g->was_armed) g->events = 0;
    g->was_armed = armed;

    const baro_reading_t *prev = g->seen ? &g->last[(g->seen - 1) % BG_KEEP] : 0;
    if (g->state == BG_COLLECT) {
        append(&g->ev, r);
        if (g->ev.n == 2 * BG_KEEP) go(g, BG_NEED_CFG, now_ms);
    } else if (g->state == BG_IDLE && g->seen >= BG_KEEP && g->events < BG_MAX_EVENTS
               && fabsf(r->pa - prev->pa) > BG_JUMP_PA) {
        memset(&g->ev, 0, sizeof(g->ev));
        for (unsigned i = 0; i < BG_KEEP; i++) append(&g->ev, &g->last[(g->seen + i) % BG_KEEP]);   // oldest first
        g->ev.temp_c[0] = prev->temp_c;
        g->ev.temp_c[1] = r->temp_c;
        append(&g->ev, r);
        g->step_ms = now_ms;
        g->step_armed = armed;
        g->events++;
        go(g, BG_COLLECT, now_ms);
    }
    g->last[g->seen++ % BG_KEEP] = *r;

    // Disarmed the height reference follows the sensor anyway, so everything is taken.
    bool use = !armed || g->seen == 1 || fabsf(r->pa - g->good_pa) <= BG_JUMP_PA;
    if (use) g->good_pa = r->pa;
    return use;
}

bool baroguard_want_cfg(baro_guard_t *g)
{
    if (g->state != BG_NEED_CFG) return false;
    g->state = BG_WAIT_CFG;
    return true;
}

void baroguard_cfg(baro_guard_t *g, const uint8_t cfg[4], bool ok)
{
    if (g->state != BG_WAIT_CFG) return;
    if (ok) memcpy(g->ev.cfg, cfg, sizeof(g->ev.cfg));
    g->ev.cfg_ok = ok;
    g->state = BG_DONE;
}

bool baroguard_event(baro_guard_t *g, uint32_t now_ms, uint32_t i2c_ok, uint32_t i2c_err, baro_event_t *out)
{
    if (g->state == BG_COLLECT && now_ms - g->since > BG_WAIT_MS) go(g, BG_NEED_CFG, now_ms);
    else if ((g->state == BG_NEED_CFG || g->state == BG_WAIT_CFG) && now_ms - g->since > BG_WAIT_MS) g->state = BG_DONE;
    if (g->state != BG_DONE) return false;
    g->ev.i2c_ok = i2c_ok;
    g->ev.i2c_err = i2c_err;
    *out = g->ev;
    g->state = BG_IDLE;
    return true;
}
