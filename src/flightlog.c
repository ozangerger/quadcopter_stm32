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
    int16_t acc_roll, acc_pitch;    // 0.1 deg, accel only
    int16_t acc_norm;               // mg
    int16_t acc_vib;                // 0.1 mg, std of |accel|
    int16_t acc_used;               // samples per log period that passed the 1 g gate (0..FLIGHTLOG_MS)
    int16_t i2_roll, i2_pitch;      // 0.1 deg, IMU2
    int16_t baro_cm;                // cm above the disarmed pressure
    int16_t alt_cm, vz_cms, alt_tgt_cm, alt_dthr, alt_hold;
} sample_t;

// AXI SRAM (see the linker script): DTCM is nearly full, and no DMA touches this.
static sample_t buf[FLIGHTLOG_LEN] __attribute__((section(".ram_d1")));
static unsigned next, count;
static unsigned dump_pos, dump_left;

void flightlog_clear(void) { next = count = dump_left = 0; }

typedef struct { int16_t g[3]; int16_t a[3]; int16_t thr; int16_t gf; } raw_t;   // 0.1 dps, mg, us, 0.1 dps
static raw_t rbuf[RAWLOG_LEN] __attribute__((section(".ram_d1")));
static unsigned rnext, rcount, rdump_pos, rdump_left;

void flightlog_raw_clear(void) { rnext = rcount = rdump_left = 0; }

static int16_t i16(float v)
{
    if (!(v > -32768.0f)) return -32768;        // also catches NaN
    return v > 32767.0f ? 32767 : (int16_t)v;
}

static int16_t i16(float v);

void flightlog_raw_add(const float gyro_dps[3], const float accel_g[3], float thr_us, float gyro_f_pitch)
{
    raw_t *r = &rbuf[rnext];
    for (int i = 0; i < 3; i++) { r->g[i] = i16(gyro_dps[i] * 10); r->a[i] = i16(accel_g[i] * 1000); }
    r->thr = i16(thr_us);
    r->gf = i16(gyro_f_pitch * 10);
    rnext = (rnext + 1) % RAWLOG_LEN;
    if (rcount < RAWLOG_LEN) rcount++;
}

void flightlog_raw_dump_start(void)
{
    rdump_pos  = (rnext + RAWLOG_LEN - rcount) % RAWLOG_LEN;
    rdump_left = rcount;
    console_printf("# raw capture: %u samples, 1 ms each, last one is the cut-off\r\n", rcount);
    console_printf("R,i,gx_dps,gy_dps,gz_dps,ax_mg,ay_mg,az_mg,thr_us,gyf_dps\r\n");
    if (!rcount) console_printf("R end\r\n");
}


// ---- system identification capture ----
typedef struct {
    int16_t g[3];          // 0.1 deg/s
    int16_t a[3];          // mg
    int16_t thr;           // us, stick collective
    int16_t m[4];          // 0.1 us, motor pulses
    int16_t tq[3];         // 0.1 us per motor, roll/pitch/yaw torque commands
    int16_t sp[2];         // 0.1 deg, roll/pitch angle setpoint
    int16_t sp_z;          // 0.1 deg/s, yaw rate setpoint
} idc_t;
static idc_t ibuf[IDCAP_LEN] __attribute__((section(".ram_d1")));
static unsigned inext, icount, idump_pos, idump_left;
static float iacc[17];
static unsigned idiv;

void flightlog_idcap_clear(void)
{
    inext = icount = idump_left = idiv = 0;
    for (int i = 0; i < 17; i++) iacc[i] = 0;
}

void flightlog_idcap_add(const float gyro_dps[3], const float accel_g[3], float thr_us,
                         const uint16_t motor_us[4], const ctrl_out_t *o)
{
    float v[17] = { gyro_dps[0] * 10, gyro_dps[1] * 10, gyro_dps[2] * 10,
                    accel_g[0] * 1000, accel_g[1] * 1000, accel_g[2] * 1000, thr_us,
                    motor_us[0] * 10.0f, motor_us[1] * 10.0f, motor_us[2] * 10.0f, motor_us[3] * 10.0f,
                    o->torque[0] * 10000, o->torque[1] * 10000, o->torque[2] * 10000,
                    o->angle_sp[0] * RAD2DEG * 10, o->angle_sp[1] * RAD2DEG * 10,
                    o->rate_sp[2] * RAD2DEG * 10 };
    for (int i = 0; i < 17; i++) iacc[i] += v[i];
    if (++idiv < IDCAP_DIV) return;
    idiv = 0;
    float k = 1.0f / IDCAP_DIV;
    idc_t *s = &ibuf[inext];
    for (int i = 0; i < 3; i++) { s->g[i] = i16(iacc[i] * k); s->a[i] = i16(iacc[3 + i] * k); }
    s->thr = i16(iacc[6] * k);
    for (int i = 0; i < 4; i++) s->m[i] = i16(iacc[7 + i] * k);
    for (int i = 0; i < 3; i++) s->tq[i] = i16(iacc[11 + i] * k);
    s->sp[0] = i16(iacc[14] * k); s->sp[1] = i16(iacc[15] * k); s->sp_z = i16(iacc[16] * k);
    for (int i = 0; i < 17; i++) iacc[i] = 0;
    inext = (inext + 1) % IDCAP_LEN;
    if (icount < IDCAP_LEN) icount++;
}

void flightlog_idcap_dump_start(void)
{
    idump_pos  = (inext + IDCAP_LEN - icount) % IDCAP_LEN;
    idump_left = icount;
    console_printf("# identification capture: %u samples, %u ms each, last one is the cut-off\r\n", icount, IDCAP_DIV);
    console_printf("I,ms,gx_dps,gy_dps,gz_dps,ax_mg,ay_mg,az_mg,thr_us,m1,m2,m3,m4,tq_r_us,tq_p_us,tq_y_us,sp_roll,sp_pitch,sp_z\r\n");
    if (!icount) console_printf("I end\r\n");
}

void flightlog_add(float roll_deg, float pitch_deg, const float gyro_dps[3],
                   const ctrl_out_t *o, float thr_us, const uint16_t motor_us[4], float vbat,
                   const fl_extra_t *x)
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
    s->acc_roll  = i16(x->acc_roll * 10);
    s->acc_pitch = i16(x->acc_pitch * 10);
    s->acc_norm  = i16(x->acc_norm_g * 1000);
    s->acc_vib   = i16(x->acc_vib_g * 10000);
    s->acc_used  = i16(x->acc_used);
    s->i2_roll   = i16(x->i2_roll * 10);
    s->i2_pitch  = i16(x->i2_pitch * 10);
    s->baro_cm   = i16(x->baro_cm);
    s->alt_cm    = i16(x->alt_cm);
    s->vz_cms    = i16(x->vz_cms);
    s->alt_tgt_cm = i16(x->alt_tgt_cm);
    s->alt_dthr  = i16(x->alt_dthr_us * 10);
    s->alt_hold  = i16(x->alt_hold);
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
                   "tq_r_us,tq_p_us,gyro_z,sp_z,rate_z,tq_y_us,int_r_us,int_p_us,int_y_us,thr_us,m1,m2,m3,m4,vbat,"
                   "acc_roll,acc_pitch,acc_norm_mg,acc_vib_mg,acc_used,i2_roll,i2_pitch,baro_cm,alt_cm,vz_cms,alt_tgt_cm,alt_dthr_us,alt_hold\r\n");
    if (!count) console_printf("F end\r\n");
}

void flightlog_dump_tick(void)
{
    for (int n = 0; n < LINES_PER_TICK && rdump_left; n++) {
        const raw_t *r = &rbuf[rdump_pos];
        console_printf("R,%u,%.1f,%.1f,%.1f,%d,%d,%d,%d,%.1f\r\n", rcount - rdump_left,
                       r->g[0] / 10.0f, r->g[1] / 10.0f, r->g[2] / 10.0f, r->a[0], r->a[1], r->a[2], r->thr, r->gf / 10.0f);
        rdump_pos = (rdump_pos + 1) % RAWLOG_LEN;
        if (--rdump_left == 0) console_printf("R end\r\n");
    }
    for (int n = 0; n < LINES_PER_TICK && idump_left; n++) {
        const idc_t *q = &ibuf[idump_pos];
        console_printf("I,%u,%.1f,%.1f,%.1f,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\r\n",
                       (icount - idump_left) * IDCAP_DIV,
                       q->g[0] / 10.0f, q->g[1] / 10.0f, q->g[2] / 10.0f, q->a[0], q->a[1], q->a[2], q->thr,
                       q->m[0] / 10.0f, q->m[1] / 10.0f, q->m[2] / 10.0f, q->m[3] / 10.0f,
                       q->tq[0] / 10.0f, q->tq[1] / 10.0f, q->tq[2] / 10.0f,
                       q->sp[0] / 10.0f, q->sp[1] / 10.0f, q->sp_z / 10.0f);
        idump_pos = (idump_pos + 1) % IDCAP_LEN;
        if (--idump_left == 0) console_printf("I end\r\n");
    }
    for (int n = 0; n < LINES_PER_TICK && dump_left; n++) {
        const sample_t *s = &buf[dump_pos];
        console_printf("F,%u,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%.2f,%.1f,%.1f,%d,%.1f,%d,%.1f,%.1f,%d,%d,%d,%d,%.1f,%d\r\n",
                       (count - dump_left) * FLIGHTLOG_MS,
                       s->roll / 10.0f, s->pitch / 10.0f, s->sp_roll / 10.0f, s->sp_pitch / 10.0f,
                       s->gyro_r / 10.0f, s->gyro_p / 10.0f, s->rate_r / 10.0f, s->rate_p / 10.0f,
                       s->tq_r / 10.0f, s->tq_p / 10.0f,
                       s->gyro_z / 10.0f, s->sp_z / 10.0f, s->rate_z / 10.0f, s->tq_y / 10.0f,
                       s->int_r / 10.0f, s->int_p / 10.0f, s->int_y / 10.0f, s->thr,
                       s->m[0], s->m[1], s->m[2], s->m[3], s->vbat / 100.0f,
                       s->acc_roll / 10.0f, s->acc_pitch / 10.0f, s->acc_norm, s->acc_vib / 10.0f,
                       s->acc_used, s->i2_roll / 10.0f, s->i2_pitch / 10.0f, s->baro_cm,
                       s->alt_cm, s->vz_cms, s->alt_tgt_cm, s->alt_dthr / 10.0f, s->alt_hold);
        dump_pos = (dump_pos + 1) % FLIGHTLOG_LEN;
        if (--dump_left == 0) console_printf("F end\r\n");
    }
}
