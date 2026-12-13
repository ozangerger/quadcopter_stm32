// Vertical estimate (height, climb rate, accelerometer bias) from the accelerometer and the
// barometer, and the altitude hold built on it. Pure arithmetic, no hardware.
//
// Hold: with the switch on and the quad above ALT_ENGAGE_M, the throttle stick commands a climb
// rate around the position it had at the moment of engaging (dead band in the middle); with
// the stick still, the height is held. Below ALT_RELEASE_M, with the switch off, a lost
// barometer or a disarm, the stick takes over again (faded in over ALT_FADE_S).
#pragma once
#include <stdbool.h>

#define ALT_OMEGA        1.8f    // rad/s: all three observer poles (tau 0.55 s)
#define ALT_ENGAGE_M     0.80f   // hold only available above this (the baro is unreliable low)
#define ALT_RELEASE_M    0.45f   // hold given up below this
#define ALT_FLOOR_M      0.75f   // the target never goes below this while holding
#define ALT_MAX_M        6.00f   // the target never goes above this
#define ALT_STICK_DEAD_US 80.0f  // stick dead band around the engage position
#define ALT_STICK_FULL_US 280.0f // stick offset for full climb rate
#define ALT_VUP_MPS      1.0f
#define ALT_VDOWN_MPS    0.8f
#define ALT_KH           1.0f    // 1/s: height error to climb rate
#define ALT_KV_US        60.0f   // us of collective per m/s of climb-rate error
#define ALT_KI_US        25.0f   // us per (m/s * s)
#define ALT_I_MAX_US     80.0f
#define ALT_DTHR_MAX_US  150.0f
#define ALT_BARO_MAX_AGE_MS 300u
#define ALT_FADE_S       3.0f    // hand-back: the collective the hold added decays over this

typedef enum { ALT_OFF = 0, ALT_ACTIVE = 1, ALT_FADE = 2 } alt_state_t;

typedef struct {
    float h, v, ba;              // m, m/s, m/s^2 (accelerometer bias)
    float baro_prev_s;           // time of the last baro sample
    float time_s;
    alt_state_t state;
    bool  latched;               // gave up: the switch has to go off before it engages again
    float target, stick0, base, integ, dthr_us, hold_out, fade, off;
    float vcmd;
} althold_t;

void althold_init(althold_t *a);
// Every IMU sample: a_up = vertical acceleration without gravity, m/s^2 (up positive).
void althold_predict(althold_t *a, float a_up, float dt);
// A new barometer sample, height above the ground reference in metres (>= 0).
void althold_baro(althold_t *a, float h_baro_m);
// Every IMU sample. `thr_us` collective reference now (stick), `stick_pwm` raw throttle channel,
// `baro_age_ms` since the last sample. Returns the throttle (0..1 scale of the mixer) to use.
// `thr_stick` is what the stick gives (0..1); `us_per_unit` converts collective us to that scale.
float althold_step(althold_t *a, bool sw_on, bool armed, unsigned baro_age_ms,
                   float stick_pwm, float thr_stick, float us_per_unit, float dt);
