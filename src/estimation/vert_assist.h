// Height help in manual flight (docs/control.md, "Height help"): cancels the vertical
// acceleration that the throttle did not ask for, and damps the climb rate. The stick
// still sets thrust; held off hover it settles to a climb speed. Pure arithmetic, no
// hardware.
#pragma once
#include <stdbool.h>

#define VA_HOVER_US    1540.0f  // collective that hovers, at the battery reference (flights 36-44)
#define VA_ACC_PER_US  0.0265f  // m/s^2 per us of collective (0.27 % of weight per us, flight 24)
#define VA_LAG_S       0.05f    // motors
#define VA_EST_HZ      1.0f     // how fast an unexpected acceleration is taken up
#define VA_DAMP_US     40.0f    // us of collective per m/s of climb: time constant 1 / (0.0265 * 40) = 0.94 s
#define VA_DAMP_MAX_US 25.0f    // limit of the damping part: the baro jumps move the climb rate
#define VA_MAX_US      60.0f    // limit of the whole correction
#define VA_ENGAGE_M    0.80f    // as the altitude hold: the barometer is unreliable low down
#define VA_RELEASE_M   0.45f
#define VA_ENGAGE_S    1.0f     // that long above VA_ENGAGE_M: the barometer spikes at take-off
#define VA_ENGAGE_US   1470.0f  // stick collective: near hover
#define VA_RELEASE_US  1450.0f  // below this the pilot is coming down to land
#define VA_FADE_S      1.0f     // a released correction runs out over this time

typedef struct {
    bool  on;
    float above_s;              // time spent above the engage height
    float cmd_us;               // collective commanded (stick + correction), through the motor lag
    float unexpected;           // m/s^2
    float out_us;               // the correction
    float fade_us_s;
} vert_assist_t;

// Every IMU sample. `allowed`: switch on and nothing else in the way. `running`: the motors are
// driven. `climb`: estimated climb rate (m/s, up). `stick_us`: the pilot's collective at the
// battery reference. `accel_up`: vertical acceleration, gravity and accelerometer bias
// removed. Returns the correction in us of collective at the battery reference.
float vert_assist_step(vert_assist_t *v, bool allowed, bool running, float height_m,
                       float climb, float stick_us, float accel_up, float dt);
