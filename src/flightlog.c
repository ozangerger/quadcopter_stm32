#include "flightlog.h"
#include "console.h"

#define RAD2DEG        57.29578f
#define LINES_PER_TICK 3

typedef struct {
    int16_t roll, pitch;            // 0.1 deg
    int16_t sp_roll, sp_pitch;      // 0.1 deg, angle wanted
    int16_t gyro_r, gyro_p;         // 0.1 deg/s, raw (bias removed)
    int16_t rate_r, rate_p;         // 0.1 deg/s, filtered
    int16_t tq_r, tq_p;             // 0.1 us per motor, controller output
    int16_t gyro_z, sp_z, rate_z;   // 0.1 deg/s: raw, wanted and filtered yaw rate
    int16_t tq_y;                   // 0.1 us per motor, yaw output
    int16_t int_r, int_p, int_y;    // 0.1 us per motor, integrator part of the output
    int16_t thr;                    // us, average throttle request
    int16_t m[4];                   // us, M1..M4
    int16_t vbat;                   // 0.01 V
} sample_t;

// AXI SRAM (see the linker script): DTCM is nearly full, and no DMA touches this.
static sample_t buf[FLIGHTLOG_LEN] __attribute__((section(".ram_d1")));
static unsigned next, count;
static unsigned dump_pos, dump_left;

void flightlog_clear(void) { next = count = dump_left = 0; }

static int16_t i16(float v)
{
    if (!(v > -32768.0f)) return -32768;        // also catches NaN
    return v > 32767.0f ? 32767 : (int16_t)v;
}

void flightlog_add(float roll_deg, float pitch_deg, const float gyro_dps[3],
                   const ctrl_out_t *o, float thr_us, const uint16_t motor_us[4], float vbat)
{
    sample_t *s = &buf[next];
    s->roll     = i16(roll_deg * 10);
    s->pitch    = i16(pitch_deg * 10);
    s->sp_roll  = i16(o->angle_sp[0] * RAD2DEG * 10);
    s->sp_pitch = i16(o->angle_sp[1] * RAD2DEG * 10);
    s->gyro_r   = i16(gyro_dps[0] * 10);
    s->gyro_p   = i16(gyro_dps[1] * 10);
    s->rate_r   = i16(o->rate[0] * RAD2DEG * 10);
    s->rate_p   = i16(o->rate[1] * RAD2DEG * 10);
    s->tq_r     = i16(o->torque[0] * 10000);
    s->tq_p     = i16(o->torque[1] * 10000);
    s->gyro_z   = i16(gyro_dps[2] * 10);
    s->sp_z     = i16(o->rate_sp[2] * RAD2DEG * 10);
    s->rate_z   = i16(o->rate[2] * RAD2DEG * 10);
    s->tq_y     = i16(o->torque[2] * 10000);
    s->int_r    = i16(o->integ[0] * 10000);
    s->int_p    = i16(o->integ[1] * 10000);
    s->int_y    = i16(o->integ[2] * 10000);
    s->thr      = i16(thr_us);
    for (int m = 0; m < 4; m++) s->m[m] = (int16_t)motor_us[m];
    s->vbat     = i16(vbat * 100);
    next = (next + 1) % FLIGHTLOG_LEN;
    if (count < FLIGHTLOG_LEN) count++;
}

void flightlog_dump_start(const char *why)
{
    dump_pos  = (next + FLIGHTLOG_LEN - count) % FLIGHTLOG_LEN;
    dump_left = count;
    console_printf("# last disarm: %s. %u samples, %u ms each; the last one is the cut-off.\r\n",
                   why, count, FLIGHTLOG_MS);
    console_printf("F,ms,roll,pitch,sp_roll,sp_pitch,gyro_r,gyro_p,rate_r,rate_p,"
                   "tq_r_us,tq_p_us,gyro_z,sp_z,rate_z,tq_y_us,int_r_us,int_p_us,int_y_us,thr_us,m1,m2,m3,m4,vbat\r\n");
    if (!count) console_printf("F end\r\n");
}

void flightlog_dump_tick(void)
{
    for (int n = 0; n < LINES_PER_TICK && dump_left; n++) {
        const sample_t *s = &buf[dump_pos];
        console_printf("F,%u,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%.2f\r\n",
                       (count - dump_left) * FLIGHTLOG_MS,
                       s->roll / 10.0f, s->pitch / 10.0f, s->sp_roll / 10.0f, s->sp_pitch / 10.0f,
                       s->gyro_r / 10.0f, s->gyro_p / 10.0f, s->rate_r / 10.0f, s->rate_p / 10.0f,
                       s->tq_r / 10.0f, s->tq_p / 10.0f,
                       s->gyro_z / 10.0f, s->sp_z / 10.0f, s->rate_z / 10.0f, s->tq_y / 10.0f,
                       s->int_r / 10.0f, s->int_p / 10.0f, s->int_y / 10.0f, s->thr,
                       s->m[0], s->m[1], s->m[2], s->m[3], s->vbat / 100.0f);
        dump_pos = (dump_pos + 1) % FLIGHTLOG_LEN;
        if (--dump_left == 0) console_printf("F end\r\n");
    }
}
