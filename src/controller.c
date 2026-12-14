#include "controller.h"
#include <math.h>
#include <string.h>

#define DEG2RAD        0.017453293f
#define PI_F           3.14159265f

#define GYRO_LPF_HZ    50.0f
#define DTERM_LPF_HZ   50.0f
#define MAX_ANGLE      (30.0f * DEG2RAD)
#define MAX_RP_RATE    (150.0f * DEG2RAD)
#define MAX_YAW_RATE   (90.0f * DEG2RAD)
// Heading hold: the yaw stick moves a heading reference, the drone follows it (docs/control.md).
#define YAW_ANGLE_P    1.5f                    // rad/s of turn per rad of heading error
#define YAW_CORR_MAX   (45.0f * DEG2RAD)       // rad/s, correction on top of the stick rate
#define YAW_REF_ACCEL  (150.0f * DEG2RAD)      // rad/s^2: about what the motors can turn the quad with
#define YAW_LEAD_MAX   (30.0f * DEG2RAD)       // the stick cannot move the reference further ahead
#define YAW_ERR_MAX    (90.0f * DEG2RAD)       // turned further than this: the reference is dragged along
// Integrator limit per axis (roll, pitch, yaw), on the 1.0 = 1000 us scale: 50, 50, 60 us.
// It has to cover a centre-of-gravity offset (about 35 us at hover for 1.5 cm).
static const float I_LIMIT[3] = { 0.05f, 0.05f, 0.10f };
#define YAW_LIMIT      0.2f
#define DEADBAND_US    8
// Feedforward: the rate of change of the commanded angle is added to the rate setpoint, so
// a stick move is followed without waiting for an angle error to build up (the motors lag
// by 50-80 ms). Gain 1 is exact for the angle loop; the derivative is low-passed.
// 0.6 up to flight 42, where quick pitch moves went about 1 deg past the command.
#define FF_ANGLE_GAIN  0.45f

// Constant yaw torque that grows with the collective throttle. The CCW pair has to run
// faster than the CW pair to hold yaw, and the gap scales with thrust. Fitted to flights 15-18
// (total yaw torque needed ~35 us at 1400 us, ~80 us at 1500 us). Set a little under the
// need, so the integrator only trims the rest. Collective t is on the 1.0 = 1000 us scale.
#define YAW_BIAS_K   0.40f
#define YAW_BIAS_T0  0.33f
// Collective added per unit of proportional yaw torque (negative yaw torque adds), capped.
// Scaled with the measured thrust sensitivity (0.27% per us, flight 24); tune it from a flight with yaw turns.
#define YAW_THRUST_K   0.18f
#define YAW_THRUST_MAX 0.010f
// The yaw torque (bias included) is kept this far under the per-motor cap, after the roll and
// pitch corrections, so a yaw turn never pushes a motor into the cap and costs collective.
// Tilt compensation: a tilted quad loses vertical thrust (T cos(tilt)), so the collective is raised
// by TILT_COLL_K per unit of extra thrust needed, 1/cos(tilt) - 1. Thrust changes about 0.27% per us
// near hover (measured in flight 24: 2.7 mg per us, 0.27% of weight), so 1% more thrust is about
// 3.7 us: K = 0.37 on the 1.0 = 1000 us scale.
// Only while flying (collective above the lift-off point) and capped.
#define TILT_COLL_K     0.37f
#define TILT_COLL_MAX   0.030f
#define TILT_MIN_COLL   0.385f
#define YAW_CAP_MARGIN 0.020f
#define YAW_LIMIT_STICK 0.10f      // yaw stick (0..1) above which the plain limit applies
#define YAW_HOLD_EXTRA  0.040f     // extra yaw torque allowed to hold the heading (stick centred)
#define FF_ANGLE_LPF_HZ 10.0f

static const ctrl_gains_t FIRST_GAINS = {
    .kp = { 0.040f,  0.040f,  0.2f  },   // roll/pitch 0.035 up to flight 42
    .ki = { 0.04f,   0.04f,   0.05f },
    .kd = { 0.0005f, 0.0005f, 0.0f },    // roll/pitch D: phase margin (docs/control.md, "Motor lag"); 0.00025 up to flight 42
    .angle_p = 3.0f,
};

// Second set, on a radio switch: a delay predictor in front of the roll and pitch P terms, and
// higher gains. They belong together: these gains without the predictor have little stability
// margin. Yaw is the same as above. From scripts/predictor_study.py.
static const ctrl_gains_t PRED_GAINS = {
    .kp = { 0.0508f,  0.0508f,  0.2f  },
    .ki = { 0.0989f,  0.0989f,  0.05f },
    .kd = { 0.00043f, 0.00043f, 0.0f },
    .angle_p = 3.23f,
};
#define PRED_I_LIMIT  0.07f     // roll and pitch; the higher I needs more room (flight 42)
#define PRED_K        270.0f    // rad/s^2 per unit of roll or pitch command ("Motor lag")
#define PRED_TAU      0.030f    // s, motor lag; assumed share of the 48 ms

// Columns: roll, pitch, yaw (docs/control.md "Mixer").
static const float MIX[4][3] = {
    { -1,  1,  1 },     // M1 front-right, CCW
    { -1, -1, -1 },     // M2 rear-right,  CW
    {  1, -1,  1 },     // M3 rear-left,   CCW
    {  1,  1, -1 },     // M4 front-left,  CW
};

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

// Shortest way round: -pi..pi. Headings are only ever compared through this.
static float wrap_pi(float a) { return remainderf(a, 2 * PI_F); }

static float stick(uint16_t us)
{
    int d = (int)us - 1500;
    if (d > -DEADBAND_US && d < DEADBAND_US) return 0;
    // Continuous: starts from 0 at the edge of the dead zone, so a radio trim of a few
    // us beyond it is a small angle (the radio trims are used to null the hover drift).
    d += d > 0 ? -DEADBAND_US : DEADBAND_US;
    return clampf(d / (500.0f - DEADBAND_US), -1, 1);
}

void ctrl_sticks_from_rc(const uint16_t *ch, ctrl_sticks_t *s)
{
    s->roll     = stick(ch[0]);
    s->pitch    = -stick(ch[1]);        // stick up reads 2000 and means nose down
    s->yaw      = stick(ch[3]);
    s->throttle = clampf((ch[2] - 1000) / 1000.0f, 0, 1);
}

// Second-order Butterworth low-pass.
static void biquad_lowpass(biquad_t *f, float cutoff_hz, float sample_hz)
{
    float k = tanf(PI_F * cutoff_hz / sample_hz), q = 0.70710678f;
    float n = 1.0f / (1.0f + k / q + k * k);
    f->b0 = k * k * n;
    f->b1 = 2 * f->b0;
    f->b2 = f->b0;
    f->a1 = 2 * (k * k - 1) * n;
    f->a2 = (1 - k / q + k * k) * n;
    f->z1 = f->z2 = 0;
}

static float biquad_apply(biquad_t *f, float x)
{
    float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}

static void predictor_reset(controller_t *c)
{
    memset(c->pred_hist, 0, sizeof(c->pred_hist));
    c->pred_motor[0] = c->pred_motor[1] = 0;
    c->pred_trim[0] = c->pred_trim[1] = 0;
    c->pred_pos = 0;
}

// Angle and rate of one axis CTRL_PRED_STEPS ahead: what the commands already sent will still
// do, added to what is measured now.
static void predict(const controller_t *c, int axis, float dt, float *angle, float *rate)
{
    float sum = 0, weighted = 0;
    for (unsigned j = 0; j < CTRL_PRED_STEPS; j++) {     // j + 1 steps ago
        float v = c->pred_hist[axis][(c->pred_pos + CTRL_PRED_STEPS - 1 - j) % CTRL_PRED_STEPS];
        sum += v;
        weighted += (float)j * v;
    }
    *angle += CTRL_PRED_STEPS * dt * *rate + PRED_K * dt * dt * weighted;
    *rate  += PRED_K * dt * sum;
}

// Feeds the predictor the command left after the mixer's limits, less the steady part, so a
// centre of gravity offset is not predicted as rotation.
static void predictor_update(controller_t *c, const float motor[4], float dt)
{
    float alpha = dt / (PRED_TAU + dt);
    for (int i = 0; i < 2; i++) {
        float applied = 0;
        for (int m = 0; m < 4; m++) applied += 0.25f * MIX[m][i] * motor[m];
        c->pred_hist[i][c->pred_pos] = c->pred_motor[i];
        c->pred_motor[i] += alpha * (applied - c->pred_trim[i] - c->pred_motor[i]);
    }
    c->pred_pos = (c->pred_pos + 1) % CTRL_PRED_STEPS;
}

void controller_init(controller_t *c, float sample_hz)
{
    for (int i = 0; i < 3; i++) {
        biquad_lowpass(&c->gyro_lpf[i], GYRO_LPF_HZ, sample_hz);
        c->prev_rate[i] = c->d_lpf[i] = c->integ[i] = 0;
        if (i < 2) c->prev_asp[i] = c->asp_rate[i] = 0;
    }
    c->started = false;
    c->yaw_sat = 0;
    c->yaw_ref = c->yaw_ref_rate = 0;
    for (int m = 0; m < 4; m++) c->motor_sat[m] = 0;
    predictor_reset(c);
    c->gains = FIRST_GAINS;
    c->axes = CTRL_ALL;
}

// Throttle gives way to attitude: scale the corrections if they cannot fit
// between idle and the per-motor ceiling, then shift the collective so that they do.
// `coll_adj` is added to the collective first (yaw thrust compensation).
// `sat[m]` reports +1/-1 for a motor that the mixer holds at the ceiling/idle (for the integrators).
static void mix(float throttle, float coll_adj, const float torque[3], float motor[4], int sat[4])
{
    float corr[4], lo = 0, hi = 0;
    for (int m = 0; m < 4; m++) {
        corr[m] = MIX[m][0] * torque[0] + MIX[m][1] * torque[1] + MIX[m][2] * torque[2];
        lo = fminf(lo, corr[m]);
        hi = fmaxf(hi, corr[m]);
    }
    float range = CTRL_MOTOR_MAX - CTRL_IDLE;
    bool scaled = hi - lo > range;
    if (scaled) {
        float k = range / (hi - lo);
        for (int m = 0; m < 4; m++) corr[m] *= k;
        lo *= k;
        hi *= k;
    }
    float want = CTRL_IDLE + throttle * (1.0f - CTRL_IDLE) + coll_adj;
    float t = clampf(want, CTRL_IDLE - lo, CTRL_MOTOR_MAX - hi);
    // The collective could not be kept: the motor with the largest correction is at the ceiling,
    // the one with the smallest at idle. Scaled corrections saturate both ends.
    bool top = scaled || want > CTRL_MOTOR_MAX - hi, bot = scaled || want < CTRL_IDLE - lo;
    for (int m = 0; m < 4; m++)
        sat[m] = (top && corr[m] >= hi - 1e-4f) ? 1 : (bot && corr[m] <= lo + 1e-4f) ? -1 : 0;
    for (int m = 0; m < 4; m++) motor[m] = clampf(t + corr[m], CTRL_IDLE, CTRL_MOTOR_MAX);
}

// Yaw rate setpoint. Below lift-off (or with yaw off) the stick sets the rate and the reference
// is the current heading, so the hold starts from wherever the drone lifts off.
static float heading_hold(controller_t *c, float yaw, float want, bool flying, float dt)
{
    if (!flying || !c->started) {
        c->yaw_ref = wrap_pi(yaw);
        c->yaw_ref_rate = want;
        return want;
    }
    c->yaw_ref_rate += clampf(want - c->yaw_ref_rate, -YAW_REF_ACCEL * dt, YAW_REF_ACCEL * dt);
    float err = wrap_pi(c->yaw_ref - yaw);
    float next = wrap_pi(err + c->yaw_ref_rate * dt);
    if (fabsf(next) <= YAW_LEAD_MAX || fabsf(next) < fabsf(err)) err = next;   // the reference moves
    err = clampf(err, -YAW_ERR_MAX, YAW_ERR_MAX);
    c->yaw_ref = wrap_pi(yaw + err);
    float corr = clampf(YAW_ANGLE_P * err, -YAW_CORR_MAX, YAW_CORR_MAX);
    return clampf(c->yaw_ref_rate + corr, -MAX_YAW_RATE, MAX_YAW_RATE);
}

const ctrl_gains_t *controller_gains(const controller_t *c, bool predictor)
{
    return predictor ? &PRED_GAINS : &c->gains;
}

void controller_update(controller_t *c, float roll_deg, float pitch_deg, float yaw_deg,
                       const float gyro_dps[3], const ctrl_sticks_t *s, bool integrate, float dt,
                       ctrl_out_t *out)
{
    const ctrl_gains_t *g = controller_gains(c, s->predictor);
    float rates[3];
    for (int i = 0; i < 3; i++) rates[i] = biquad_apply(&c->gyro_lpf[i], gyro_dps[i] * DEG2RAD);

    // Angle loop for roll and pitch; heading hold for yaw. `sp` follows the measured angle and
    // feeds the integrators, `sp_p` and `rate_p` feed the P terms and are predicted with the
    // predictor set.
    float sp[3], sp_p[3], rate_p[3] = { rates[0], rates[1], rates[2] };
    out->angle_sp[0] = s->roll * MAX_ANGLE;
    out->angle_sp[1] = s->pitch * MAX_ANGLE;
    float ff_alpha = dt / (dt + 1.0f / (2 * PI_F * FF_ANGLE_LPF_HZ));
    float att[2] = { roll_deg * DEG2RAD, pitch_deg * DEG2RAD };
    for (int i = 0; i < 2; i++) {
        float d = c->started ? (out->angle_sp[i] - c->prev_asp[i]) / dt : 0;
        c->prev_asp[i] = out->angle_sp[i];
        c->asp_rate[i] += ff_alpha * (d - c->asp_rate[i]);
        float ahead = att[i];
        if (s->predictor) predict(c, i, dt, &ahead, &rate_p[i]);
        sp[i] = clampf(g->angle_p * (out->angle_sp[i] - att[i]) + FF_ANGLE_GAIN * c->asp_rate[i],
                       -MAX_RP_RATE, MAX_RP_RATE);
        sp_p[i] = clampf(g->angle_p * (out->angle_sp[i] - ahead) + FF_ANGLE_GAIN * c->asp_rate[i],
                         -MAX_RP_RATE, MAX_RP_RATE);
    }
    bool flying = (c->axes & CTRL_YAW) && CTRL_IDLE + s->throttle * (1.0f - CTRL_IDLE) >= TILT_MIN_COLL;
    sp[2] = sp_p[2] = heading_hold(c, yaw_deg * DEG2RAD, s->yaw * MAX_YAW_RATE, flying, dt);

    float alpha = dt / (dt + 1.0f / (2 * PI_F * DTERM_LPF_HZ));
    for (int i = 0; i < 3; i++) {
        float rate = rates[i];
        float accel = c->started ? (rate - c->prev_rate[i]) / dt : 0;
        c->prev_rate[i] = rate;
        c->d_lpf[i] += alpha * (accel - c->d_lpf[i]);

        float err = sp[i] - rate;
        bool on = c->axes & (1u << i);
        // Anti-windup (conditional integration): hold the integrator while the output it feeds is
        // saturated and its next step would push further in. Letting it back out stays allowed.
        // Saturated means a motor held at the ceiling or idle by the mixer, or the yaw torque
        // limited by the cap or YAW_LIMIT.
        float inc = g->ki[i] * err;
        float limit = s->predictor && i < 2 ? PRED_I_LIMIT : I_LIMIT[i];
        bool frozen = i == 2 && ((c->yaw_sat > 0 && inc > 0) || (c->yaw_sat < 0 && inc < 0));
        for (int m = 0; m < 4; m++) {
            float push = MIX[m][i] * inc;
            if ((c->motor_sat[m] > 0 && push > 0) || (c->motor_sat[m] < 0 && push < 0)) frozen = true;
        }
        c->integ[i] = integrate && on
                    ? (frozen ? c->integ[i]
                              : clampf(c->integ[i] + inc * dt, -limit, limit)) : 0;
        // The predictor keeps the last integrator value while the integrator is off in flight
        // (tilted past 20 degrees): the offset it was holding is still there.
        if (i < 2 && integrate && on) c->pred_trim[i] = c->integ[i];
        out->torque[i] = on ? g->kp[i] * (sp_p[i] - rate_p[i]) + c->integ[i]
                              - g->kd[i] * c->d_lpf[i]                     // D on measurement
                            : 0;
        out->rate_sp[i] = sp[i];
        out->rate[i] = rate;
        out->integ[i] = c->integ[i];
    }
    c->started = true;
    int clip = out->torque[2] > YAW_LIMIT ? 1 : out->torque[2] < -YAW_LIMIT ? -1 : 0;
    out->torque[2] = clampf(out->torque[2], -YAW_LIMIT, YAW_LIMIT);
    float coll_adj = 0;
    c->yaw_sat = clip;
    if (c->axes & (1u << 2)) {
        float ref = s->throttle_ref > 0 ? s->throttle_ref : s->throttle;
        float coll_ref = CTRL_IDLE + ref * (1.0f - CTRL_IDLE);
        float bias = coll_ref > YAW_BIAS_T0 ? YAW_BIAS_K * (coll_ref - YAW_BIAS_T0) : 0;
        float yaw = out->torque[2] + bias;
        // Limit the yaw torque so that no motor goes above the cap: the CCW pair (yaw +) in a
        // clockwise turn, the CW pair (yaw -) in a counter-clockwise one. The roll and pitch
        // corrections come first. The bias itself is never limited.
        float coll = CTRL_IDLE + s->throttle * (1.0f - CTRL_IDLE);
        float hi = 1e3f, lo = -1e3f;
        for (int m = 0; m < 4; m++) {
            float room = CTRL_MOTOR_MAX - YAW_CAP_MARGIN - coll
                         - (MIX[m][0] * out->torque[0] + MIX[m][1] * out->torque[1]);
            if (MIX[m][2] > 0) hi = fminf(hi, room); else lo = fmaxf(lo, -room);
        }
        hi = fmaxf(hi, bias);
        lo = fminf(lo, bias);
        // A turn the pilot asks for is held under the cap. Holding the heading against a drift (stick
        // centred) may go YAW_HOLD_EXTRA beyond it, at the price of some collective: in flight 22
        // the plain limit stopped the controller from countering a drift of -40 deg/s at 1520 us,
        // because the hover itself needs ~100 us of yaw.
        float extra = fabsf(s->yaw) > YAW_LIMIT_STICK ? 0.0f : YAW_HOLD_EXTRA;
        if (yaw > hi + extra) { yaw = hi + extra; c->yaw_sat = 1; }
        else if (yaw < lo - extra) { yaw = lo - extra; c->yaw_sat = -1; }
        out->torque[2] = yaw;
        // The CCW pair runs faster, so its thrust moves more per us than the CW pair's. Lowering
        // the CCW pair for a yaw turn therefore loses a little net thrust (about 1.2% per 25 us)
        // and raising it gains some. Cancel that with the proportional yaw part, linear in it.
        float p_yaw = yaw - bias - c->integ[2];
        coll_adj = clampf(-YAW_THRUST_K * p_yaw, -YAW_THRUST_MAX, YAW_THRUST_MAX);
    }
    float coll_now = CTRL_IDLE + s->throttle * (1.0f - CTRL_IDLE);
    if (coll_now >= TILT_MIN_COLL) {
        float cr = cosf(roll_deg * DEG2RAD), cp = cosf(pitch_deg * DEG2RAD);
        float c_tilt = fmaxf(cr * cp, 0.7f);
        coll_adj += clampf(TILT_COLL_K * (1.0f / c_tilt - 1.0f), 0, TILT_COLL_MAX);
    }
    mix(s->throttle, coll_adj, out->torque, out->motor, c->motor_sat);
    if (s->motors_running) predictor_update(c, out->motor, dt);
    else predictor_reset(c);
}
