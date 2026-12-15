// Radio link lost in flight (docs/control.md, "Link loss"): instead of stopping the motors,
// come down level at a steady rate and stop them on the ground. Pure arithmetic, no hardware.
#pragma once
#include <stdbool.h>

#define FS_ENTER_US     1420.0f  // stick collective above which the quad counts as flying
#define FS_STICK_TAU_S  0.3f     // over this long
#define FS_VDOWN_MPS    0.5f     // descent rate
#define FS_HOVER_US     1540.0f  // collective that hovers, at the battery reference
#define FS_HOVER_TAU_S  3.0f     // the descent starts from the stick averaged over this long in flight,
#define FS_HOVER_DEV_US 60.0f    // at most this far from FS_HOVER_US
#define FS_KV_US        60.0f    // us per m/s of climb rate error, as the altitude hold
#define FS_KI_US        25.0f    // us per (m/s * s)
#define FS_I_MAX_US     120.0f
#define FS_BLIND_US     1510.0f  // without a height estimate: a little under hover ...
#define FS_BLIND_S      8.0f     // ... for this long, then ramp down
#define FS_MIN_US       1350.0f  // ramped down to here: motors stop
#define FS_MAX_US       1620.0f
#define FS_BLEND_S      0.5f     // from the last stick position to the controller
#define FS_GRACE_S      2.0f     // to get the descent going before "not descending" counts
#define FS_STALL_MPS    0.15f    // sinking slower than this for FS_STALL_S: on the ground
#define FS_STALL_S      1.0f
#define FS_SINK_MPS     0.4f     // sinking faster than this while ramping down, for FS_SINK_S:
#define FS_SINK_S       0.3f     // still in the air, back to the controller
#define FS_RAMP_US_S    100.0f
#define FS_TIMEOUT_S    30.0f    // ramp down whatever the estimate says
#define FS_RETAKE_S     0.2f     // good link, SwA down and stick up this long: pilot again

typedef enum { FS_IDLE = 0, FS_DESCEND, FS_LANDING } fs_state_t;

typedef struct {
    fs_state_t state;
    float stick_f;              // pilot's collective, low-passed while the link is good
    float hover_dev;            // the same over longer, flying only, less FS_HOVER_US
    float t, stall_s, sink_s, back_s;
    float thr_us, start_us, integ;
    bool  sw_seen_down;         // SwA seen down since the link was lost
    const char *why;            // set with FS_STOP
} failsafe_t;

typedef struct {
    bool  armed, running;       // running: the motors are driven
    bool  allowed;              // may start a descent (not on the rig)
    bool  link_ok;
    bool  sw_down, sw_up;       // SwA; only looked at with a good link
    float stick_us;             // collective the stick asks for; only with a good link
    bool  height_ok;            // barometer fresh
    float climb;                // m/s, up
} fs_in_t;

typedef enum {
    FS_PILOT,                   // the pilot flies (or arming stops the motors, as usual)
    FS_AUTO,                    // fly thr_us with the sticks centred
    FS_STOP,                    // disarm; reason in why
} fs_out_t;

// Every millisecond, before arming.
fs_out_t failsafe_step(failsafe_t *f, const fs_in_t *in, float dt);
