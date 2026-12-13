#include "cal_manager.h"
#include "console.h"
#include "estimation/gyro_cal.h"
#include <string.h>

// SwC on CH6 (index 5): up 1000 / middle 1500 / down 2000.
#define SWC_CH          5
#define THR_CH          2
#define SWC_HOLD_MS     500u
#define THR_LOW_MAX_US  1050u

typedef enum { SWC_UP, SWC_MID, SWC_DOWN, SWC_UNKNOWN } swc_pos_t;

static gyrocal_t gcal[CAL_NUM_IMUS];
static bool      active[CAL_NUM_IMUS];      // IMU present
static bool      ready[CAL_NUM_IMUS];       // bias valid
static float     bias[CAL_NUM_IMUS][3];
static float     trim_roll, trim_pitch;
static float     level[CAL_NUM_IMUS][2];    // each IMU's level trim of the current run
static bool      has_level[CAL_NUM_IMUS];
static unsigned  retries[CAL_NUM_IMUS];     // boot restarts after the other IMU was done
static bool      boot_run;                  // current run is the boot calibration

// SwC trigger state
static swc_pos_t sw_pos = SWC_UNKNOWN;
static uint32_t  sw_since;
static bool      sw_armed;                  // seen "up" since the last trigger
static bool      sw_acted;

static swc_pos_t swc_decode(uint16_t us)
{
    if (us < 1250) return SWC_UP;
    if (us < 1750) return SWC_MID;
    return SWC_DOWN;
}

static void start_all(bool with_level)
{
    for (int i = 0; i < CAL_NUM_IMUS; i++) {
        has_level[i] = false;
        retries[i] = 0;
        if (active[i]) gyrocal_start(&gcal[i], with_level);
    }
}

// The level trim is the mean over the IMUs that measured it, like the accelerometer in flight.
static void apply_level(void)
{
    float r = 0, p = 0;
    int n = 0;
    for (int i = 0; i < CAL_NUM_IMUS; i++) {
        if (!has_level[i]) continue;
        r += level[i][0];
        p += level[i][1];
        n++;
    }
    if (!n) return;
    trim_roll = r / n;
    trim_pitch = p / n;
    console_printf("[cal] level trim roll %+.2f pitch %+.2f deg from %d IMU%s (RAM only)\r\n",
                   trim_roll, trim_pitch, n, n > 1 ? "s" : "");
}

static void finished(void)
{
    if (cal_busy()) return;
    apply_level();
    for (int i = 0; i < CAL_NUM_IMUS; i++) has_level[i] = false;
    boot_run = false;
}

void cal_abort(int imu)
{
    if (!active[imu] || gcal[imu].status != GYROCAL_RUNNING) return;
    gcal[imu].status = GYROCAL_IDLE;
    console_printf("[cal] IMU%d calibration abandoned\r\n", imu + 1);
    finished();
}

void cal_boot_start(const bool imu_ok[CAL_NUM_IMUS])
{
    for (int i = 0; i < CAL_NUM_IMUS; i++) { active[i] = imu_ok[i]; ready[i] = false; }
    boot_run = true;
    start_all(false);
}

void cal_feed(int imu, const icm_sample_t *s)
{
    gyrocal_t *c = &gcal[imu];
    if (!active[imu] || c->status != GYROCAL_RUNNING) return;

    gyrocal_status_t st = gyrocal_feed(c, s->gyro_dps, s->accel_g);
    if (st == GYROCAL_RUNNING) return;

    if (st == GYROCAL_DONE) {
        memcpy(bias[imu], c->bias_dps, sizeof(bias[imu]));
        ready[imu] = true;
        console_printf("[cal] IMU%d gyro bias %+.3f %+.3f %+.3f dps\r\n", imu + 1,
                       bias[imu][0], bias[imu][1], bias[imu][2]);
        if (c->want_level) {
            level[imu][0] = c->trim_roll_deg;
            level[imu][1] = c->trim_pitch_deg;
            has_level[imu] = true;
        }
    } else if (boot_run && st == GYROCAL_FAIL_MOVED && !(ready[1 - imu] && ++retries[imu] >= 3)) {
        gyrocal_start(c, false);                 // boot: keep trying until still, unless only
        return;                                  // this IMU is the one that never settles
    } else {
        console_printf("[cal] IMU%d %s (std %.2f %.2f %.2f, p2p %.1f %.1f %.1f dps)\r\n",
                       imu + 1, gyrocal_status_str(st),
                       c->last_std[0], c->last_std[1], c->last_std[2],
                       c->last_p2p[0], c->last_p2p[1], c->last_p2p[2]);
    }
    finished();
}

void cal_rc_update(const ibus_state_t *rc, uint32_t now)
{
    if (!ibus_link_ok(rc, now)) { sw_pos = SWC_UNKNOWN; return; }

    swc_pos_t p = swc_decode(rc->ch[SWC_CH]);
    if (p != sw_pos) { sw_pos = p; sw_since = now; sw_acted = false; return; }
    if (sw_acted || now - sw_since < SWC_HOLD_MS) return;
    sw_acted = true;                             // act once per stable position

    if (p == SWC_UP) { sw_armed = true; return; }
    if (!sw_armed) {
        console_printf("[cal] SwC must go to UP before it can trigger\r\n");
        return;
    }
    if (rc->ch[THR_CH] > THR_LOW_MAX_US) {
        console_printf("[cal] ignored: throttle not low\r\n");
        return;
    }
    if (cal_busy()) return;

    sw_armed = false;
    boot_run = false;
    bool level = (p == SWC_DOWN);
    console_printf("[cal] %s started: keep the quad still%s\r\n",
                   level ? "gyro + level trim" : "gyro", level ? " and level" : "");
    start_all(level);
}

void cal_rc_reset(void)
{
    sw_pos = SWC_UNKNOWN;
    sw_armed = false;
}

bool cal_busy(void)
{
    for (int i = 0; i < CAL_NUM_IMUS; i++)
        if (active[i] && gcal[i].status == GYROCAL_RUNNING) return true;
    return false;
}

bool cal_gyro_ready(int imu) { return ready[imu]; }

void cal_correct_gyro(int imu, const float in[3], float out[3])
{
    for (int i = 0; i < 3; i++) out[i] = in[i] - bias[imu][i];
}

void cal_level_trim(float *roll, float *pitch) { *roll = trim_roll; *pitch = trim_pitch; }

void cal_print_status(void)
{
    for (int i = 0; i < CAL_NUM_IMUS; i++) {
        if (!active[i]) continue;
        console_printf("  IMU%d gyro cal: %s%s", i + 1, gyrocal_status_str(gcal[i].status),
                       ready[i] ? "" : " (no bias yet)");
        if (ready[i])
            console_printf(", bias %+.3f %+.3f %+.3f dps", bias[i][0], bias[i][1], bias[i][2]);
        console_printf("\r\n");
    }
    console_printf("  level trim roll %+.2f pitch %+.2f deg\r\n", trim_roll, trim_pitch);
}
