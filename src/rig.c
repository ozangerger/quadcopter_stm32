#include "rig.h"
#include "console.h"

#define RAD2DEG   57.29578f
#define STEP      1.5f
#define LINES_PER_TICK 3

typedef struct {
    int16_t angle_sp, angle;        // 0.1 deg
    int16_t rate_sp, rate, raw;     // 0.1 deg/s
    int16_t torque, integ;          // 0.1 us
    int16_t throttle;               // us
} rig_sample_t;

enum { P_RATE_P, P_RATE_I, P_RATE_D, P_ANGLE_P, P_COUNT };
static const char *const NAME[P_COUNT] = { "rate P", "rate I", "rate D", "angle P" };
enum { AXIS_ROLL, AXIS_PITCH, AXIS_ARM, AXIS_COUNT };
static unsigned axis;
static const char *const AXIS_NAME[AXIS_COUNT] = { "roll", "pitch", "arm (roll+pitch)" };
static const unsigned AXIS_DRIVEN[AXIS_COUNT]  = { CTRL_ROLL, CTRL_PITCH, CTRL_ROLL | CTRL_PITCH };

// With the rod along an arm, roll and pitch share the roll gains.
static void mirror_gains(controller_t *c)
{
    if (axis != AXIS_ARM) return;
    c->gains.kp[1] = c->gains.kp[0];
    c->gains.ki[1] = c->gains.ki[0];
    c->gains.kd[1] = c->gains.kd[0];
}

// Lowest non-zero step and highest allowed value.
static const float FLOOR[P_COUNT] = { 0.005f, 0.002f, 0.0002f, 1.0f };
static const float CEIL[P_COUNT]  = { 0.15f,  0.15f,  0.004f,  8.0f };

static bool     active;
static unsigned sel;

static rig_sample_t log_buf[RIG_LOG_LEN];
static unsigned log_next, log_count;
static unsigned dump_pos, dump_left;

unsigned rig_axis_index(void)       { return axis == AXIS_PITCH ? 1u : 0u; }
bool     rig_integrator_allowed(void) { return axis != AXIS_ARM; }

static float *param(controller_t *c, unsigned p)
{
    unsigned a = rig_axis_index();
    switch (p) {
    case P_RATE_P: return &c->gains.kp[a];
    case P_RATE_I: return &c->gains.ki[a];
    case P_RATE_D: return &c->gains.kd[a];
    default:       return &c->gains.angle_p;
    }
}

static void show(controller_t *c)
{
    console_printf("rig: %s axis | rate P %.4f I %.4f D %.5f | angle P %.2f | selected: %s\r\n",
                   AXIS_NAME[axis], *param(c, P_RATE_P), *param(c, P_RATE_I),
                   *param(c, P_RATE_D), *param(c, P_ANGLE_P), NAME[sel]);
}

void rig_enter(controller_t *c)
{
    active = true;
    axis = AXIS_ROLL;
    sel = P_RATE_P;
    c->axes = CTRL_ROLL;
    console_printf("\r\n*** RIG MODE: PROPS MAY BE ON. Quad fixed on the rod, stand clear, SwA up stops. ***\r\n"
                   "1 rate P  2 rate I  3 rate D  4 angle P   + / -  change (disarmed)\r\n"
                   "x roll/pitch/arm axis   s show   l print log   q leave\r\n");
    show(c);
}

void rig_leave(controller_t *c)
{
    active = false;
    c->axes = CTRL_ALL;
    console_printf("rig: left, all axes on again (gains kept until reboot)\r\n");
}

bool     rig_active(void)     { return active; }

bool rig_key(int key, controller_t *c, bool armed)
{
    if (!active) return false;
    bool change = key == '+' || key == '=' || key == '-';
    if (key >= '1' && key < '1' + P_COUNT) {
        sel = (unsigned)(key - '1');
    } else if (change || key == 'x' || key == 'q' || key == 'l') {
        if (armed) { console_printf("rig: disarm first (SwA up)\r\n"); return true; }
        if (change) {
            float *v = param(c, sel);
            if (key == '-') {
                *v = *v / STEP;
                if (*v < FLOOR[sel] * 0.99f) *v = 0;
            } else {
                *v = *v > 0 ? *v * STEP : FLOOR[sel];
                if (*v > CEIL[sel]) *v = CEIL[sel];
            }
            mirror_gains(c);
        } else if (key == 'x') {
            axis = (axis + 1u) % AXIS_COUNT;
            c->axes = AXIS_DRIVEN[axis];
            mirror_gains(c);
        } else if (key == 'q') {
            rig_leave(c);
            return true;
        } else {
            dump_pos = (log_next + RIG_LOG_LEN - log_count) % RIG_LOG_LEN;
            dump_left = log_count;
            console_printf("L,ms,angle_sp,angle,rate_sp,rate,gyro_raw,torque_us,integ_us,thr_us (%u lines)\r\n",
                           log_count);
            return true;
        }
    } else if (key != 's') {
        return false;
    }
    show(c);
    return true;
}

void rig_log_clear(void) { log_next = log_count = dump_left = 0; }

static int16_t i16(float v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }

void rig_log_add(const ctrl_out_t *o, float angle_deg, float raw_rate_dps, float throttle_us)
{
    rig_sample_t *s = &log_buf[log_next];
    unsigned a = rig_axis_index();      // not `axis`: the arm axis would read yaw
    s->angle_sp = i16(o->angle_sp[a] * RAD2DEG * 10);
    s->angle    = i16(angle_deg * 10);
    s->rate_sp  = i16(o->rate_sp[a] * RAD2DEG * 10);
    s->rate     = i16(o->rate[a] * RAD2DEG * 10);
    s->raw      = i16(raw_rate_dps * 10);
    s->torque   = i16(o->torque[a] * 10000);
    s->integ    = i16(o->integ[a] * 10000);
    s->throttle = i16(throttle_us);
    log_next = (log_next + 1) % RIG_LOG_LEN;
    if (log_count < RIG_LOG_LEN) log_count++;
}

void rig_dump_tick(void)
{
    for (int n = 0; n < LINES_PER_TICK && dump_left; n++) {
        const rig_sample_t *s = &log_buf[dump_pos];
        console_printf("L,%u,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d\r\n",
                       (log_count - dump_left) * RIG_LOG_MS, s->angle_sp / 10.0f, s->angle / 10.0f,
                       s->rate_sp / 10.0f, s->rate / 10.0f, s->raw / 10.0f,
                       s->torque / 10.0f, s->integ / 10.0f, s->throttle);
        dump_pos = (dump_pos + 1) % RIG_LOG_LEN;
        if (--dump_left == 0) console_printf("L end\r\n");
    }
}
