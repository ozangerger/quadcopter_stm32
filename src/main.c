// Bench firmware: reads both IMUs at 1 kHz, calibrates the gyros, runs the
// attitude estimate, reads the receiver, streams it all over USB, and drives the
// motors from the stabiliser (controller.h) when armed (arming.h). PROPS OFF.
// Motor outputs send 1000 us from boot so the ESCs can arm.
//
// Console keys:
//   b  body-axis stream, 10 Hz (default)    r  raw chip-axis stream, 10 Hz
//   n  noise/bias stats every 1 s           p  pause output
//   c  RC channels from iBUS, 10 Hz        a  attitude (roll/pitch/yaw), 10 Hz
//   i  re-initialise IMUs                   h  help
//   m  stabiliser view: what the mixer asks of each motor, armed or not
//   v  battery voltage, 5 Hz
//   RIG!  (typed exactly) single-axis rig tuning, PROPS ON (docs/rig_test.md)
//   d  raw SPI register dump
//   DFU!  (typed exactly) reboot into the DFU bootloader for flashing
//   ESCCAL!  (typed exactly) ESC throttle-range calibration, PROPS OFF,
//      battery unplugged at the start (docs/calibration.md section 1)
//   MOTORS!  (typed exactly) motor test mode, PROPS OFF:
//      1-4 spin S1-S4 alone for 3 s, +/- test throttle (0 = reset to 1100),
//      w pin self-test, q leave motor test,
//      any other key stops the motors
#include "arming.h"
#include "battery.h"
#include "board.h"
#include "clock.h"
#include "console.h"
#include "controller.h"
#include "gpio.h"
#include "time.h"
#include "drivers/icm426xx.h"
#include "drivers/spi.h"
#include "drivers/ibus.h"
#include "drivers/motors.h"
#include "drivers/vbat.h"
#include "drivers/baro.h"
#include "drivers/sdmmc.h"
#include "storage/sdlog.h"
#include "storage/sdxfer.h"
#include "fault.h"
#include "rig.h"
#include "flightlog.h"
#include "estimation/lpf2.h"
#include "estimation/notch.h"
#include "estimation/alt_hold.h"
#include "estimation/vert_assist.h"
#include "estimation/baro_guard.h"
#include "estimation/imu_fusion.h"
#include "cal_manager.h"
#include "watchdog.h"
#include "estimation/attitude.h"
#include "tusb.h"
#include <math.h>
#include <string.h>

static icm_dev_t imus[2] = {
    { .name = "IMU1", .spi = IMU1_SPI, .cs_port = IMU1_CS_PORT, .cs_pin = IMU1_CS_PIN,
      .map = AXIS_MAP_MATEK_V3_IMU1 },
    { .name = "IMU2", .spi = IMU2_SPI, .cs_port = IMU2_CS_PORT, .cs_pin = IMU2_CS_PIN,
      .map = AXIS_MAP_MATEK_V3_IMU2 },
};
#define NUM_IMUS 2

// Per-IMU accumulator: accel g[0..2], gyro dps[3..5], temp [6]
typedef struct {
    uint32_t n;
    double   sum[7];
    double   sumsq[7];
    int16_t  last_raw[6];
    uint32_t read_errors;
} stats_t;

static stats_t win[NUM_IMUS];     // short window for the 10 Hz stream
static stats_t noise[NUM_IMUS];   // 1 s window for noise stats

typedef enum { MODE_BODY, MODE_RAW, MODE_NOISE, MODE_RC, MODE_ATT, MODE_MIX, MODE_VBAT, MODE_BARO, MODE_PAUSE } out_mode_t;

static attitude_t att;
static attitude_t att2;           // IMU2's own filter, only for the flight log
static imuf_t   imufusion;        // health of the two IMUs and their combination
static unsigned imu_used;         // which went into the last tick: bit 0 IMU1, bit 1 IMU2
static uint32_t imu_reads[2], imu_stale[2];   // reads, and those without a new sample

// Accelerometer low-pass in front of the attitude filters: motor vibration is
// far above 15 Hz and, unfiltered, it made the 1 g gate reject almost every sample.
#define ACC_LPF_HZ 15.0f
typedef struct { lpf2_t f[3]; } acc_lpf_t;
static acc_lpf_t alpf[2];
static void acc_lpf_init(void)
{
    for (int i = 0; i < 2; i++) for (int a = 0; a < 3; a++) lpf2_init(&alpf[i].f[a], ACC_LPF_HZ, 1000.0f);
}
static void acc_lpf_apply(int imu, const float in[3], float out[3])
{
    for (int a = 0; a < 3; a++) out[a] = lpf2_apply(&alpf[imu].f[a], in[a]);
}

// Gyro notch bank (throttle tracked). Applied to the gyro for both the controller and
// the attitude filters. The accel correction is strong on the ground (it fixes level
// before lift-off) and weak in flight, where thrust points along body z and the
// accel cannot see a real tilt: the gyro carries it.
#define ATT_KP_FLIGHT    0.1f
#define ATT_KP_FLIGHT_US 1300.0f
static notch_t gnotch[NOTCH_N], gnotch2[NOTCH_N];
static notch_t gres;                      // fixed resonance notch, IMU1 roll and pitch
static uint32_t gnotch_ms;

// Raw 1 kHz capture state, set by controller_step (armed with the throttle stick up).
static bool  raw_cap;
static float raw_thr_us;
static float stick_thr_us;                // before battery compensation: follows the motor speed

static float baro_height_cm(void);
static float acc_body_g[3];              // accelerometer as used, last sample (g)
#define DEG2RAD_F 0.017453293f
static vert_assist_t assist;            // height help in manual flight
static althold_t alt;                    // fused height / climb rate and the altitude hold
static uint32_t baro_last_ms;            // millis() of the last barometer sample
#define VERT_SW_CH 7                     // CH8 (SwD): height help on above 1700 us
#define ALT_SW_CH 6                      // CH7: altitude hold on above 1700 us
// Both off for the first flights after the rear-left ESC failure (flight 48).
#define ALT_HOLD_ENABLE 0
#define PREDICTOR_ENABLE 0
static bool predictor_on(void) { return PREDICTOR_ENABLE && !rig_active(); }   // the rig tunes the plain set
// Accelerometer as used, summed over one log period (flight log diagnostics).
static struct { float sum[3], nsum, nsq; unsigned n, used; } facc;
static void facc_add(const float a[3], bool used)
{
    float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    for (int i = 0; i < 3; i++) facc.sum[i] += a[i];
    facc.nsum += n; facc.nsq += n * n; facc.n++;
    if (used) facc.used++;
}
static fl_extra_t facc_take(float tr, float tp)
{
    fl_extra_t x = { 0 };
    if (facc.n) {
        float m[3];
        for (int i = 0; i < 3; i++) m[i] = facc.sum[i] / facc.n;
        float mean = facc.nsum / facc.n, var = facc.nsq / facc.n - mean * mean;
        x.acc_roll  = atan2f(-m[1], -m[2]) * 57.29578f - tr;
        x.acc_pitch = atan2f(m[0], sqrtf(m[1] * m[1] + m[2] * m[2])) * 57.29578f - tp;
        x.acc_norm_g = mean;
        x.acc_vib_g  = var > 0 ? sqrtf(var) : 0;
        x.acc_used   = (float)facc.used;
    }
    memset(&facc, 0, sizeof(facc));
    if (att2.initialised) {
        float r, p, y;
        attitude_euler_deg(&att2, &r, &p, &y);
        x.i2_roll = r - tr; x.i2_pitch = p - tp;
    }
    x.baro_cm = baro_height_cm();
    x.alt_cm = alt.h * 100.0f; x.vz_cms = alt.v * 100.0f;
    x.alt_tgt_cm = alt.state == ALT_OFF ? 0 : alt.target * 100.0f;
    x.alt_dthr_us = alt.dthr_us; x.alt_hold = (float)alt.state;
    if (alt.state == ALT_OFF && (assist.on || assist.out_us != 0)) {    // height help: 3 on, 4 fading
        x.alt_dthr_us = assist.out_us; x.alt_hold = assist.on ? 3.0f : 4.0f;
    }
    return x;
}
static controller_t ctrl;
static ctrl_out_t   ctrl_out;
static uint32_t     ctrl_ms;       // millis() of the last controller step
static uint16_t     motor_cmd[4] = { MOTOR_MIN_US, MOTOR_MIN_US, MOTOR_MIN_US, MOTOR_MIN_US };
static fl_extra_t   log_extra;     // diagnostics of the last 20 ms, for both logs
#define CTRL_STALE_MS 20u
#define ATT_KP 1.0f   // Mahony accel gain: ~1 s tilt correction time constant
static out_mode_t mode = MODE_BODY;

static void reboot_to_bootloader(void);

static void board_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN
                  | RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOEEN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN | RCC_APB2ENR_SPI4EN;
    (void)RCC->APB2ENR;

    gpio_config(LED_BLUE_PORT, LED_BLUE_PIN, GPIO_OUT, 0, GPIO_SPEED_LOW);
    gpio_config(LED_GREEN_PORT, LED_GREEN_PIN, GPIO_OUT, 0, GPIO_SPEED_LOW);

    // Chip selects high (inactive) before the buses come up.
    gpio_write(IMU1_CS_PORT, IMU1_CS_PIN, true);
    gpio_write(IMU2_CS_PORT, IMU2_CS_PIN, true);
    gpio_write(SPI4_SPARE_CS_PORT, SPI4_SPARE_CS_PIN, true);
    gpio_config(IMU1_CS_PORT, IMU1_CS_PIN, GPIO_OUT, 0, GPIO_SPEED_HIGH);
    gpio_config(IMU2_CS_PORT, IMU2_CS_PIN, GPIO_OUT, 0, GPIO_SPEED_HIGH);
    gpio_config(SPI4_SPARE_CS_PORT, SPI4_SPARE_CS_PIN, GPIO_OUT, 0, GPIO_SPEED_HIGH);

    // SPI1: PA5 SCK, PA6 MISO, PD7 MOSI (AF5)
    gpio_config(GPIOA, 5, GPIO_AF, 5, GPIO_SPEED_HIGH);
    gpio_config(GPIOA, 6, GPIO_AF, 5, GPIO_SPEED_HIGH);
    gpio_config(GPIOD, 7, GPIO_AF, 5, GPIO_SPEED_HIGH);
    // SPI4: PE12 SCK, PE13 MISO, PE14 MOSI (AF5)
    gpio_config(GPIOE, 12, GPIO_AF, 5, GPIO_SPEED_HIGH);
    gpio_config(GPIOE, 13, GPIO_AF, 5, GPIO_SPEED_HIGH);
    gpio_config(GPIOE, 14, GPIO_AF, 5, GPIO_SPEED_HIGH);
}

static void imus_init(void)
{
    for (int i = 0; i < NUM_IMUS; i++) {
        spi_init(imus[i].spi, SPI_DIV_16);         // 6.25 MHz for setup
        icm_init(&imus[i]);
        if (imus[i].ok) spi_set_div(imus[i].spi, SPI_DIV_8);   // 12.5 MHz for data
        memset(&win[i], 0, sizeof(win[i]));
        memset(&noise[i], 0, sizeof(noise[i]));
    }
    bool present[NUM_IMUS] = { imus[0].ok, imus[1].ok };
    imuf_init(&imufusion, present);
    imu_used = 0;
}

// Each chip's own sample rate by the MCU clock: its data-ready flag, polled far faster than it sets.
static void print_odr(void)
{
    unsigned n[NUM_IMUS] = { 0 };
    for (int i = 0; i < NUM_IMUS; i++) if (imus[i].ok) icm_data_ready(&imus[i]);    // drop what is pending
    uint32_t t0 = micros();
    while (micros() - t0 < 5000000u) {
        watchdog_feed();
        for (int i = 0; i < NUM_IMUS; i++) if (imus[i].ok && icm_data_ready(&imus[i])) n[i]++;
    }
    motors_heartbeat();
    for (int i = 0; i < NUM_IMUS; i++)
        console_printf("IMU%d: %.1f samples/s; %lu of %lu reads had no new sample since boot\r\n", i + 1,
                       n[i] / 5.0f, (unsigned long)imu_stale[i], (unsigned long)imu_reads[i]);
}

static void print_status(void)
{
    console_printf("\r\nquadcopter_stm32 IMU test, CPU %lu MHz\r\n",
                   (unsigned long)(SystemCoreClock / 1000000));
    uint32_t rsr = fault_reset_flags();
    console_printf("Reset cause (RCC_RSR=%08lX):%s%s%s%s%s%s\r\n", (unsigned long)rsr,
                   (rsr & RCC_RSR_PORRSTF)  ? " power-on" : "",
                   (rsr & RCC_RSR_PINRSTF)  ? " pin"      : "",
                   (rsr & RCC_RSR_SFTRSTF)  ? " software" : "",
                   (rsr & RCC_RSR_IWDG1RSTF)? " watchdog" : "",
                   (rsr & RCC_RSR_BORRSTF)  ? " brown-out": "",
                   (rsr & RCC_RSR_LPWRRSTF) ? " low-power": "");
    const fault_record_t *f = fault_last();
    if (f) {
        console_printf("LAST RESET WAS A CRASH (#%lu in a row): PC=%08lX LR=%08lX PSR=%08lX\r\n"
                       "  CFSR=%08lX HFSR=%08lX MMFAR=%08lX BFAR=%08lX\r\n",
                       (unsigned long)f->crashes, (unsigned long)f->pc, (unsigned long)f->lr,
                       (unsigned long)f->psr, (unsigned long)f->cfsr, (unsigned long)f->hfsr,
                       (unsigned long)f->mmfar, (unsigned long)f->bfar);
    }
    if (fault_safe_mode()) console_printf("SAFE MODE: IMUs not started (press i to try)\r\n");
    for (int i = 0; i < NUM_IMUS; i++) {
        console_printf("  IMU%d %-9s on SPI%d  WHO_AM_I 0x%02X -> %s\r\n",
                       i + 1, imus[i].name, i == 0 ? 1 : 4, imus[i].whoami,
                       imus[i].ok ? "OK" : "FAIL");
    }
    for (int i = 0; i < NUM_IMUS; i++)
        console_printf("  IMU%d health: %s%s\r\n", i + 1, imuf_health_str(imuf_health(&imufusion, i)),
                       imu_used & (1u << i) ? ", in use" : ", NOT in use");
    cal_print_status();
    console_printf("  SD log: %s\r\n", sdlog_status());
    console_printf("  battery %.2f V (%s)\r\n", battery_volts(), battery_state_str(battery_state()));
    console_printf("Keys: b body  r raw  n noise  c rc  a attitude  p pause  i re-init  d dump  m mix  v battery  u baro  s sd card  o imu rates  l flight log  g raw capture  k id capture  h help  (DFU! = bootloader)\r\n"
                   "Body axes: x forward, y right, z down. Flat and still: accel ~ (0, 0, -1) g\r\n\r\n");
}

static void accumulate(stats_t *s, const icm_sample_t *x)
{
    double v[7] = { x->accel_g[0], x->accel_g[1], x->accel_g[2],
                    x->gyro_dps[0], x->gyro_dps[1], x->gyro_dps[2], x->temp_c };
    for (int k = 0; k < 7; k++) { s->sum[k] += v[k]; s->sumsq[k] += v[k] * v[k]; }
    memcpy(s->last_raw, x->accel_raw, sizeof(x->accel_raw));
    memcpy(s->last_raw + 3, x->gyro_raw, sizeof(x->gyro_raw));
    s->n++;
}

static double mean(const stats_t *s, int k) { return s->n ? s->sum[k] / s->n : 0; }

static double stdev(const stats_t *s, int k)
{
    if (s->n < 2) return 0;
    double m = mean(s, k);
    double var = s->sumsq[k] / s->n - m * m;
    return var > 0 ? sqrt(var) : 0;
}

static void print_stream(void)
{
    for (int i = 0; i < NUM_IMUS; i++) {
        stats_t *s = &win[i];
        if (!imus[i].ok) {
            console_printf("I%d --- not detected ---                                  ", i + 1);
        } else if (mode == MODE_RAW) {
            console_printf("I%d raw A %6d %6d %6d  G %6d %6d %6d   ", i + 1,
                           s->last_raw[0], s->last_raw[1], s->last_raw[2],
                           s->last_raw[3], s->last_raw[4], s->last_raw[5]);
        } else {
            console_printf("I%d A[g] %+5.2f %+5.2f %+5.2f  G[dps] %+7.2f %+7.2f %+7.2f  %4.1fC   ",
                           i + 1, mean(s, 0), mean(s, 1), mean(s, 2),
                           mean(s, 3), mean(s, 4), mean(s, 5), mean(s, 6));
        }
        uint32_t errs = s->read_errors;
        memset(s, 0, sizeof(*s));
        s->read_errors = errs;
    }
    console_printf("\r\n");
}

static void print_noise(void)
{
    console_printf("--- 1 s stats (mean / std) ---\r\n");
    for (int i = 0; i < NUM_IMUS; i++) {
        stats_t *s = &noise[i];
        if (!imus[i].ok) continue;
        double an = sqrt(mean(s, 0) * mean(s, 0) + mean(s, 1) * mean(s, 1) + mean(s, 2) * mean(s, 2));
        console_printf("I%d n=%lu err=%lu |a|=%.3f g\r\n", i + 1,
                       (unsigned long)s->n, (unsigned long)s->read_errors, an);
        console_printf("   accel g  x %+.4f/%.4f  y %+.4f/%.4f  z %+.4f/%.4f\r\n",
                       mean(s, 0), stdev(s, 0), mean(s, 1), stdev(s, 1), mean(s, 2), stdev(s, 2));
        console_printf("   gyro dps x %+.3f/%.3f  y %+.3f/%.3f  z %+.3f/%.3f\r\n",
                       mean(s, 3), stdev(s, 3), mean(s, 4), stdev(s, 4), mean(s, 5), stdev(s, 5));
        memset(s, 0, sizeof(*s));
    }
}

// Raw register dump at a slow SPI clock, to debug detection.
static void debug_dump(void)
{
    static const uint8_t regs[] = { 0x75, 0x11, 0x14, 0x4C, 0x4E, 0x4F, 0x50, 0x76 };
    for (int i = 0; i < NUM_IMUS; i++) {
        for (int mode = 3; mode >= 0; mode -= 3) {
            spi_init(imus[i].spi, SPI_DIV_64);
            if (mode == 0) imus[i].spi->CFG2 &= ~(SPI_CFG2_CPOL | SPI_CFG2_CPHA);
            console_printf("IMU%d %s SPI mode %d  CFG1=%08lX CFG2=%08lX SR=%08lX\r\n",
                           i + 1, imus[i].name, mode, (unsigned long)imus[i].spi->CFG1,
                           (unsigned long)imus[i].spi->CFG2, (unsigned long)imus[i].spi->SR);
            for (unsigned r = 0; r < sizeof(regs); r++) {
                uint8_t rx[4] = { 0 };
                bool ok = icm_debug_read(&imus[i], regs[r], rx, 3);
                console_printf("  reg 0x%02X -> %02X %02X %02X %02X %s\r\n", regs[r],
                               rx[0], rx[1], rx[2], rx[3], ok ? "" : "TIMEOUT");
            }
        }
        spi_init(imus[i].spi, imus[i].ok ? SPI_DIV_8 : SPI_DIV_16);
    }
    console_printf("GPIOC MODER=%08lX ODR=%08lX  GPIOA MODER=%08lX AFRL=%08lX\r\n",
                   (unsigned long)GPIOC->MODER, (unsigned long)GPIOC->ODR,
                   (unsigned long)GPIOA->MODER, (unsigned long)GPIOA->AFR[0]);
}

static void print_rc(void)
{
    static uint32_t last_frames;
    ibus_state_t rc;
    ibus_get(&rc);
    uint32_t age = millis() - rc.last_frame_ms;
    static bool first = true;
    uint32_t rate = first ? 0 : (rc.frames - last_frames) * 10;   // printed at 10 Hz
    first = false;
    last_frames = rc.frames;

    if (rc.frames == 0) {
        console_printf("RC: no iBUS frames yet (uart err %lu, crc err %lu)\r\n",
                       (unsigned long)rc.uart_errors, (unsigned long)rc.checksum_errors);
        return;
    }
    console_printf("%s M %4u %4u %4u %4u | %.1f V | ", arming_armed() ? "ARMED" : "disarmed",
                   motor_cmd[0], motor_cmd[1], motor_cmd[2], motor_cmd[3], battery_volts());
    console_printf("R %4u P %4u T %4u Y %4u | CH5 %4u CH6 %4u CH7 %4u CH8 %4u CH9 %4u CH10 %4u"
                   " | ctrl %s | vert %s | %3lu fr/s age %4lu ms crc %lu uart %lu%s\r\n",
                   rc.ch[0], rc.ch[1], rc.ch[2], rc.ch[3], rc.ch[4], rc.ch[5],
                   rc.ch[6], rc.ch[7], rc.ch[8], rc.ch[9],
                   predictor_on() ? "PREDICTOR" : "normal",
                   assist.on ? "ACTIVE" : ibus_link_ok(&rc, millis()) && rc.ch[VERT_SW_CH] > 1700 ? "on" : "off",
                   (unsigned long)rate, (unsigned long)age,
                   (unsigned long)rc.checksum_errors, (unsigned long)rc.uart_errors,
                   !ibus_link_ok(&rc, millis()) ? "  LINK LOST" : "");
}

static void print_attitude(void)
{
    if (!att.initialised) {
        console_printf("attitude: waiting for gyro calibration (keep still)\r\n");
        return;
    }
    float r, p, y, tr, tp;
    attitude_euler_deg(&att, &r, &p, &y);
    cal_level_trim(&tr, &tp);
    console_printf("roll %+7.2f  pitch %+7.2f  yaw %+7.2f deg   accel %s%s\r\n",
                   r - tr, p - tp, y, att.accel_used ? "used" : "IGNORED",
                   cal_busy() ? "   [calibrating]" : "");
}

// Battery compensation. The throttle needed to hover rises as the pack sags: about 1450-1460 us
// at 12.2-12.5 V and 1520-1540 us at 11.0-11.1 V (flights 19 and 20), which fits an offset
// above idle that scales with (V_REF / V)^1.6. Scaling the stick throttle by this gain keeps
// the hover at the same stick position and the thrust at full stick the same. The voltage is
// slowly filtered, so the extra load of a throttle change does not feed back into the throttle.
#define BATT_REF_V       11.1f
#define BATT_COMP_EXP    1.6f
#define BATT_COMP_MIN    0.75f
#define BATT_COMP_MAX    1.25f
#define BATT_COMP_TAU_S  2.0f
static float batt_throttle_gain(void)
{
    static float vf;
    float v = battery_volts();
    if (!(v > 6.0f)) return 1.0f;                  // no reading yet
    if (vf <= 0 || !arming_armed()) vf = v;        // follow while on the ground
    else vf += (v - vf) * (0.001f / (0.001f + BATT_COMP_TAU_S));
    float k = powf(BATT_REF_V / vf, BATT_COMP_EXP);
    return k < BATT_COMP_MIN ? BATT_COMP_MIN : k > BATT_COMP_MAX ? BATT_COMP_MAX : k;
}

// One controller step. Sticks are centred and throttle zero without a radio link.
// ---- Barometer (DPS310): pressure, temperature and height above the pressure at the start of
// the measurement (key u). The 32-sample window gives the noise in centimetres.
#define BARO_WIN 32
static float baro_pa, baro_tc, baro_p0, baro_hist[BARO_WIN];
static unsigned baro_ref_n, baro_count, baro_rate_n;
static uint32_t baro_rate_t0;
static float baro_rate_hz;
static baro_guard_t baro_guard;          // rejects impossible steps and records them
static baro_event_t baro_step;           // the last one, for key u
static unsigned baro_steps;              // since boot

static void baro_task(uint32_t now)
{
    float pa, tc;
    bool got = baro_poll(&pa, &tc);
    uint8_t cfg[4];
    bool cfg_ok;
    if (baro_take_cfg(cfg, &cfg_ok)) baroguard_cfg(&baro_guard, cfg, cfg_ok);
    if (baroguard_want_cfg(&baro_guard)) baro_request_cfg();
    if (baroguard_event(&baro_guard, now, baro_dbg.ok, baro_dbg.err, &baro_step)) {
        baro_steps++;
        if (baro_guard.step_armed) sdlog_event(&baro_step, baro_guard.step_ms);
    }
    if (!got) return;

    baro_reading_t r = { .rdy = baro_dbg.raw[8], .pa = pa, .temp_c = tc };
    memcpy(r.raw, baro_dbg.raw, sizeof(r.raw));
    bool use = baroguard_sample(&baro_guard, &r, arming_armed(), now);
    baro_pa = pa; baro_tc = tc;                      // logged and shown as read, good or not
    baro_rate_n++;
    if (now - baro_rate_t0 >= 1000) { baro_rate_hz = baro_rate_n * 1000.0f / (now - baro_rate_t0); baro_rate_n = 0; baro_rate_t0 = now; }
    if (!use) return;                                // the altitude hold lets go after ALT_BARO_MAX_AGE_MS
    baro_last_ms = now;
    if (baro_ref_n < 16) {                           // reference = mean of the first 16 samples
        baro_p0 = baro_ref_n == 0 ? pa : baro_p0 + (pa - baro_p0) / (baro_ref_n + 1);
        baro_ref_n++;
    } else if (!arming_armed()) {
        baro_p0 += (pa - baro_p0) * (1.0f / 160.0f);  // disarmed: follow the weather, tau 5 s
    }
    baro_hist[baro_count++ % BARO_WIN] = baro_height_m(pa, baro_p0);
    if (baro_ref_n >= 16) althold_baro(&alt, fmaxf(baro_height_m(pa, baro_p0), 0.0f));   // the arming ground is the floor
}

static float baro_height_cm(void)
{
    return baro_ok() && baro_ref_n >= 16 ? baro_height_m(baro_pa, baro_p0) * 100.0f : 0.0f;
}

static void print_baro(void)
{
    if (!baro_ok()) { console_printf("baro: not found (I2C2 0x76)\r\n"); return; }
    unsigned n = baro_count < BARO_WIN ? baro_count : BARO_WIN;
    float mean = 0, var = 0;
    for (unsigned i = 0; i < n; i++) mean += baro_hist[i];
    if (n) mean /= n;
    for (unsigned i = 0; i < n; i++) var += (baro_hist[i] - mean) * (baro_hist[i] - mean);
    float sd = n > 1 ? sqrtf(var / (n - 1)) : 0;
    console_printf("baro %9.2f Pa  %5.1f C  height %7.1f cm  noise(1s) %4.1f cm  %4.1f Hz\r\n",
                   baro_pa, baro_tc, baro_height_m(baro_pa, baro_p0) * 100.0f, sd * 100.0f, baro_rate_hz);
    console_printf("  fused height %6.1f cm  climb %+5.1f cm/s  accel bias %+5.2f m/s2  hold %d  target %5.0f cm\r\n",
                   alt.h * 100.0f, alt.v * 100.0f, alt.ba, (int)alt.state, alt.target * 100.0f);
    console_printf("  i2c ok %u err %u  raw %02x%02x%02x %02x%02x%02x %02x%02x %02x\r\n", baro_dbg.ok, baro_dbg.err,
                   baro_dbg.raw[0], baro_dbg.raw[1], baro_dbg.raw[2], baro_dbg.raw[3], baro_dbg.raw[4],
                   baro_dbg.raw[5], baro_dbg.raw[6], baro_dbg.raw[7], baro_dbg.raw[8]);
    if (baro_steps)
        console_printf("  steps %u, last: %.0f -> %.0f Pa, %.1f -> %.1f C, cfg %02x %02x %02x %02x%s\r\n",
                       baro_steps, baro_step.pa[BG_KEEP - 1], baro_step.pa[BG_KEEP],
                       baro_step.temp_c[0], baro_step.temp_c[1], baro_step.cfg[0], baro_step.cfg[1],
                       baro_step.cfg[2], baro_step.cfg[3], baro_step.cfg_ok ? "" : " (not read)");
}

// ---- microSD (key s, disarmed only): restart the logger, then show the card and its first sector.
static uint8_t sd_buf[512] __attribute__((aligned(4)));
static void sd_probe(void)
{
    console_printf("SD: starting...\r\n");
    watchdog_feed();
    sdlog_prepare();
    motors_heartbeat();                             // the loop stood still on purpose
    console_printf("SD log: %s\r\n", sdlog_status());
    const sd_card_t *c = sd_card();
    if (!c->ok) { console_printf("SD: FAILED at %s\r\n", sd_error()); return; }
    console_printf("SD: ok, %s, %lu sectors = %lu MB, OCR %08lx, RCA %04lx, CID %02x%02x%02x%02x%02x%02x%02x%02x...\r\n",
                   c->sdhc ? "SDHC/SDXC" : "SDSC", (unsigned long)c->sectors, (unsigned long)(c->sectors / 2048),
                   (unsigned long)c->ocr, (unsigned long)c->rca, c->cid[0], c->cid[1], c->cid[2], c->cid[3],
                   c->cid[4], c->cid[5], c->cid[6], c->cid[7]);
    if (!sd_read_block(0, sd_buf)) { console_printf("SD: read of sector 0 FAILED: %s\r\n", sd_error()); return; }
    console_printf("SD: sector 0 signature %02x%02x (55aa = valid), partition 1 type %02x start %lu size %lu,"
                   " partition 2 type %02x\r\n", sd_buf[510], sd_buf[511], sd_buf[0x1BE + 4],
                   (unsigned long)(sd_buf[0x1BE + 8] | sd_buf[0x1BE + 9] << 8 | sd_buf[0x1BE + 10] << 16 | (uint32_t)sd_buf[0x1BE + 11] << 24),
                   (unsigned long)(sd_buf[0x1BE + 12] | sd_buf[0x1BE + 13] << 8 | sd_buf[0x1BE + 14] << 16 | (uint32_t)sd_buf[0x1BE + 15] << 24),
                   sd_buf[0x1CE + 4]);
}

static void controller_step(const float gyro_dps[3])
{
    ibus_state_t rc;
    ibus_get(&rc);
    ctrl_sticks_t sticks = { 0 };
    if (ibus_link_ok(&rc, millis())) ctrl_sticks_from_rc(rc.ch, &sticks);
    float r, p, y, tr, tp;
    attitude_euler_deg(&att, &r, &p, &y);
    cal_level_trim(&tr, &tp);
    // Vertical estimate every sample: vertical acceleration (up, gravity removed) from the
    // accelerometer through the attitude, low-passed at 10 Hz.
    static float a_up_f;
    {
        float rr = (r - tr) * DEG2RAD_F, pp = (p - tp) * DEG2RAD_F;
        float f_down = -sinf(pp) * acc_body_g[0] + sinf(rr) * cosf(pp) * acc_body_g[1] + cosf(rr) * cosf(pp) * acc_body_g[2];
        a_up_f += ((-f_down - 1.0f) * 9.81f - a_up_f) * 0.059f;
        althold_predict(&alt, a_up_f, 0.001f);
    }
    float thr_stick = arming_throttle();           // 0 while disarmed, bench limited
    sticks.predictor = predictor_on();
    sticks.motors_running = arming_armed() && thr_stick > 0;
    bool alt_sw = ALT_HOLD_ENABLE && ibus_link_ok(&rc, millis()) && rc.ch[ALT_SW_CH] > 1700;
    sticks.throttle_ref = althold_step(&alt, alt_sw, arming_armed() && thr_stick > 0,
                                       millis() - baro_last_ms, rc.ch[2], thr_stick,
                                       (1.0f - CTRL_IDLE) * 1000.0f, 0.001f);
    // Height help, on top of the stick: not with the altitude hold, on the rig, when tipped far
    // or without a barometer (it gates on the height).
    {
        const float us_per_unit = (1.0f - CTRL_IDLE) * 1000.0f;
        bool allowed = ibus_link_ok(&rc, millis()) && rc.ch[VERT_SW_CH] > 1700 && !rig_active()
                       && alt.state == ALT_OFF && millis() - baro_last_ms < ALT_BARO_MAX_AGE_MS
                       && fabsf(r - tr) < 30.0f && fabsf(p - tp) < 30.0f;
        float us = vert_assist_step(&assist, allowed, arming_armed() && thr_stick > 0, alt.h, alt.v,
                                    ARM_RUN_MIN_US + sticks.throttle_ref * us_per_unit, a_up_f - alt.ba, 0.001f);
        if (us != 0) sticks.throttle_ref = fminf(fmaxf(sticks.throttle_ref + us / us_per_unit, 0.0f), 1.0f);
    }
    sticks.throttle = sticks.throttle_ref * batt_throttle_gain();
    // The integrator only runs on the rig: otherwise there is no telling whether
    // the quad is free to move, and it would wind up.
    float thr_us = ARM_RUN_MIN_US + sticks.throttle * (MOTOR_MAX_US - ARM_RUN_MIN_US);
    // Normal mode: only above the throttle where the quad gets light (about 1385 us),
    // so it cannot wind up while sitting on the ground (zeroed again below it).
    // Also frozen when tipped more than 20 degrees, so a quad lying on its side cannot wind up.
    bool integrate = arming_armed()
                     && (rig_active() ? rig_integrator_allowed() && thr_us >= RIG_I_MIN_THR_US
                                      : thr_us >= FLIGHT_I_MIN_THR_US
                                        && fabsf(r - tr) < 20.0f && fabsf(p - tp) < 20.0f);
    controller_update(&ctrl, r - tr, p - tp, y, gyro_dps, &sticks, integrate, 0.001f, &ctrl_out);
    ctrl_ms = millis();

    static uint32_t log_tick;
    static bool was_armed;
    if (arming_armed() && !was_armed) { rig_log_clear(); flightlog_clear(); flightlog_raw_clear(); flightlog_idcap_clear(); }
    raw_cap = arming_armed() && sticks.throttle > 0;
    raw_thr_us = thr_us;
    stick_thr_us = ARM_RUN_MIN_US + sticks.throttle_ref * (MOTOR_MAX_US - ARM_RUN_MIN_US);
    was_armed = arming_armed();
    static uint32_t fl_tick;
    if (++fl_tick >= FLIGHTLOG_MS) {
        fl_tick = 0;
        log_extra = facc_take(tr, tp);
        if (arming_armed() && sticks.throttle > 0)          // not while armed but idle
            flightlog_add(r - tr, p - tp, gyro_dps, &ctrl_out, thr_us, motor_cmd, battery_volts(), &log_extra);
    }
    if (rig_active() && arming_armed() && sticks.throttle > 0 && ++log_tick >= RIG_LOG_MS) {
        log_tick = 0;
        unsigned a = rig_axis_index();
        rig_log_add(&ctrl_out, a ? p - tp : r - tr, gyro_dps[a], thr_us);
    }
}

// SD card log: the whole armed time, stick low included. `gyro` is notch filtered (as the
// controller sees it), `raw_gyro` and `accel` are only bias corrected.
// One IMU's sample as read, into the SD log's form: body axes, still in LSB.
static void tick_add(sdlog_tick_t *t, int i, const imu_axis_map_t *m, const icm_sample_t *s, uint32_t us)
{
    for (int k = 0; k < 3; k++) {
        int g = m->sign[k] * s->gyro_raw[m->axis[k]], a = m->sign[k] * s->accel_raw[m->axis[k]];
        t->imu[i].g[k] = (int16_t)(g > 32767 ? 32767 : g);
        t->imu[i].a[k] = (int16_t)(a > 32767 ? 32767 : a);
    }
    t->t_us[i] = (uint16_t)us;
    t->temp[i] = (int16_t)(s->temp_c * 100.0f);
    t->flags |= (uint8_t)((1u << i) | (s->fresh ? 4u << i : 0));
}

static void sd_log_step(const float gyro[3], const float raw_gyro[3], const float accel[3], const sdlog_tick_t *tick)
{
    if (!sdlog_accumulate(raw_gyro, accel, tick)) return;
    float r, p, y, tr, tp;
    attitude_euler_deg(&att, &r, &p, &y);
    cal_level_trim(&tr, &tp);
    fl_sample_t s;
    flightlog_pack(&s, r - tr, p - tp, gyro, &ctrl_out, raw_thr_us, motor_cmd, battery_volts(), &log_extra);
    ibus_state_t rc;
    ibus_get(&rc);
    sdlog_extra_t x = { .link = ibus_link_ok(&rc, millis()), .yaw = (int16_t)(y * 10.0f) };
    for (unsigned i = 0; i < SDLOG_RC_CH; i++) x.rc[i] = rc.ch[i];
    sdlog_push(&s, &x, millis());
}

// Opens and ends the SD log with arming; once disarmed, closes the file and prepares the next.
static void sd_log_update(uint32_t now)
{
    static bool was;
    bool armed = arming_armed();
    if (armed && !was) {
        const ctrl_gains_t *g = controller_gains(&ctrl, predictor_on());    // the set that flies
        sdlog_info_t info = { .period_ms = SDLOG_DIV, .angle_p = g->angle_p };
        for (int i = 0; i < 3; i++) {
            info.kp[i] = g->kp[i]; info.ki[i] = g->ki[i]; info.kd[i] = g->kd[i];
        }
        cal_level_trim(&info.trim_roll, &info.trim_pitch);
        for (int i = 0; i < NUM_IMUS; i++) {
            static const float zero[3];
            float minus[3];
            if (!cal_gyro_ready(i)) continue;
            cal_correct_gyro(i, zero, minus);
            for (int k = 0; k < 3; k++) info.gyro_bias[i][k] = -minus[k];
        }
        sdlog_start(&info, now);
    }
    if (!armed && was) sdlog_stop(arming_last_disarm(), now);
    was = armed;
    if (!armed && !sdxfer_active() && sdlog_close_due(now)) {     // closing remounts the card
        watchdog_feed();
        sdlog_prepare();                            // blocks; motors are off
        motors_heartbeat();
        console_printf("SD log: %s\r\n", sdlog_status());
    }
}

// Each motor's difference from the average, in us, and which ones are above it.
static void print_mix(void)
{
    if (!att.initialised) {
        console_printf("mix: waiting for gyro calibration (keep still)\r\n");
        return;
    }
    float r, p, y, tr, tp, avg = 0, d[4];
    attitude_euler_deg(&att, &r, &p, &y);
    cal_level_trim(&tr, &tp);
    for (int m = 0; m < 4; m++) avg += ctrl_out.motor[m] / 4;
    for (int m = 0; m < 4; m++) d[m] = (ctrl_out.motor[m] - avg) * 1000;
    console_printf("roll %+6.1f pitch %+6.1f | avg %4.0f us | M1 %+6.1f M2 %+6.1f M3 %+6.1f M4 %+6.1f | up:%s%s%s%s\r\n",
                   r - tr, p - tp, 1000 + avg * 1000, d[0], d[1], d[2], d[3],
                   d[0] > 2 ? " M1" : "", d[1] > 2 ? " M2" : "", d[2] > 2 ? " M3" : "", d[3] > 2 ? " M4" : "");
}

// ---- Motor test (props off) ----
#define MT_DEFAULT_US 1100
#define MT_MAX_US     1300
#define MT_SPIN_MS    3000u
static uint16_t mt_us = MT_DEFAULT_US;
static int      mt_spin = -1;           // output being spun, -1 = none
static uint32_t mt_until;
static bool     mt_active;

// Vibration sweep ('v' in the motor test, props off): all motors stopped, then each alone, with
// the spread of IMU1 measured while it turns. A bent shaft or an unbalanced bell stands out.
#define VS_SETTLE_MS  1000u
#define VS_MEASURE_MS 2000u
static int      vs_step = -1;           // -1 off, 0 = all stopped, 1..4 = S1..S4 turning
static uint32_t vs_t0;
static stats_t  vs_stats;
static float    vs_acc_mg[5], vs_gyro_dps[5];

static void vib_begin(int step)
{
    vs_step = step;
    vs_t0 = millis();
    memset(&vs_stats, 0, sizeof(vs_stats));
    motors_all_min();
    if (step > 0) motors_set_us(step - 1, mt_us);
}

static void vib_cancel(void)
{
    if (vs_step < 0) return;
    vs_step = -1;
    motors_all_min();
    console_printf("vibration test: cancelled\r\n");
}

static void vib_sample(const icm_sample_t *x)
{
    if (vs_step >= 0 && millis() - vs_t0 >= VS_SETTLE_MS) accumulate(&vs_stats, x);
}

static void vib_tick(void)
{
    if (vs_step < 0 || millis() - vs_t0 < VS_SETTLE_MS + VS_MEASURE_MS) return;
    float a = 0, g = 0;
    for (int k = 0; k < 3; k++) {
        float sa = (float)stdev(&vs_stats, k) * 1000.0f, sg = (float)stdev(&vs_stats, k + 3);
        a += sa * sa;
        g += sg * sg;
    }
    vs_acc_mg[vs_step] = sqrtf(a);
    vs_gyro_dps[vs_step] = sqrtf(g);
    if (vs_step < (int)MOTOR_COUNT) {
        vib_begin(vs_step + 1);
        return;
    }
    vs_step = -1;
    motors_all_min();
    console_printf("vibration at %u us, rms of all three axes:\r\n  stopped  accel %6.1f mg  gyro %6.2f dps\r\n",
                   mt_us, vs_acc_mg[0], vs_gyro_dps[0]);
    for (unsigned i = 1; i <= MOTOR_COUNT; i++)
        console_printf("  S%u       accel %6.1f mg  gyro %6.2f dps\r\n", i, vs_acc_mg[i], vs_gyro_dps[i]);
}

static void motor_test_stop_spin(const char *why)
{
    if (mt_spin >= 0) console_printf("motor test: S%d stopped (%s)\r\n", mt_spin + 1, why);
    mt_spin = -1;
    motors_all_min();
}

static void motor_test_off(const char *why)
{
    if (!mt_active) return;
    vib_cancel();
    mt_active = false;
    mt_spin = -1;
    motors_all_min();
    console_printf("motor test: ended, outputs at %u us (%s)\r\n", MOTOR_MIN_US, why);
}

static void motor_test_on(void)
{
    motors_enable(true);
    motors_all_min();
    mt_active = true;
    mt_spin = -1;
    console_printf("\r\n*** MOTOR TEST: PROPS MUST BE OFF ***\r\n"
                   "Outputs on at %u us, %lu Hz frame (f toggles 400/50): ESCs arm (beeps) once the battery is in.\r\n"
                   "1-4 spin S1-S4 for 3 s at %u us, +/- change by 10 us (max %u), 0 reset, w pin check,\r\n"
                   "v runs each in turn and reports the vibration, q leaves the test, any other key stops.\r\n",
                   MOTOR_MIN_US, (unsigned long)motors_frame_hz(), mt_us, MT_MAX_US);
}

// Returns true if the key was a motor-test command.
static bool motor_test_key(int c)
{
    if (!mt_active) return false;
    if (vs_step >= 0 && c != 'q') { vib_cancel(); return true; }   // any key stops the sweep
    if (c == 'v') {
        mt_spin = -1;
        mode = MODE_PAUSE;                  // keep the streaming views out of the report
        console_printf("vibration test: %u us, about %u s, do not touch the drone. Any key stops.\r\n",
                       mt_us, (unsigned)(5u * (VS_SETTLE_MS + VS_MEASURE_MS) / 1000u));
        vib_begin(0);
        return true;
    }
    if (c >= '1' && c <= '4') {
        motors_all_min();
        mt_spin = c - '1';
        mt_until = millis() + MT_SPIN_MS;
        motors_set_us(mt_spin, mt_us);
        console_printf("motor test: S%d at %u us for 3 s\r\n", mt_spin + 1, mt_us);
        return true;
    }
    if (c == '+' || c == '=' || c == '-') {
        int v = mt_us + (c == '-' ? -10 : 10);
        if (v < (int)MOTOR_MIN_US) v = MOTOR_MIN_US;
        if (v > MT_MAX_US) v = MT_MAX_US;
        mt_us = (uint16_t)v;
        if (mt_spin >= 0) motors_set_us(mt_spin, mt_us);
        console_printf("motor test: throttle %u us\r\n", mt_us);
        return true;
    }
    if (c == 'q') { motor_test_off("q"); return true; }
    if (c == '0') {
        mt_us = MT_DEFAULT_US;
        if (mt_spin >= 0) motors_set_us(mt_spin, mt_us);
        console_printf("motor test: throttle %u us\r\n", mt_us);
        return true;
    }
    if (c == 'w') {                         // pin self-test at the current outputs
        for (unsigned i = 0; i < MOTOR_COUNT; i++) {
            motor_pin_check_t r;
            motors_pin_check(i, 100, &r);
            console_printf("S%u: set %u us -> pin high %.1f%%, %.0f Hz, pulse %.0f us\r\n",
                           i + 1, motors_get_us(i), r.duty * 100, r.freq_hz, r.pulse_us);
        }
        return true;
    }
    motor_test_stop_spin("key");            // any other key: stop, then normal handling
    return false;
}

// ---- ESC calibration (docs/calibration.md section 1) ----
// Battery voltage sensing is not implemented yet, so the battery steps are
// confirmed by the user instead of detected.
typedef enum { EC_IDLE, EC_CONFIRM, EC_HIGH, EC_LOW } escal_state_t;
static escal_state_t ec_state = EC_IDLE;
static uint32_t ec_since;
static char ec_buf[4];
static unsigned ec_len;

static void escal_set_all(uint16_t us)
{
    for (unsigned i = 0; i < MOTOR_COUNT; i++) motors_set_us(i, us);
}

static void escal_start(void)
{
    mt_active = false;
    mt_spin = -1;
    motors_enable(false);
    ec_state = EC_CONFIRM;
    ec_since = millis();
    ec_len = 0;
    console_printf("\r\n*** ESC CALIBRATION ***\r\n"
                   "Props OFF, frame held, battery UNPLUGGED.\r\n"
                   "With the battery in, or on an ESC with calibration disabled, motors spin at FULL throttle.\r\n"
                   "Type YES and Enter to continue, anything else cancels.\r\n");
}

static void escal_finish(const char *why)
{
    if (ec_state == EC_IDLE) return;
    if (motors_enabled()) escal_set_all(MOTOR_MIN_US);
    ec_state = EC_IDLE;
    console_printf("esccal: %s\r\n", why);
}

// Returns true if the key was consumed by the calibration.
static bool escal_key(int c)
{
    switch (ec_state) {
    case EC_IDLE:
        return false;
    case EC_CONFIRM:
        if (c == '\r' || c == '\n') {
            if (battery_state() != BATT_ABSENT) {
                ec_state = EC_IDLE;
                console_printf("\r\nesccal: cancelled, unplug the battery first (%.1f V seen)\r\n",
                               battery_volts());
            } else if (ec_len == 3 && ec_buf[0] == 'Y' && ec_buf[1] == 'E' && ec_buf[2] == 'S') {
                motors_enable(true);
                escal_set_all(MOTOR_MAX_US);
                ec_state = EC_HIGH;
                ec_since = millis();
                console_printf("esccal: outputs at %u us (full).\r\n"
                               "PLUG IN THE BATTERY NOW. The ESCs beep to show they learned the top.\r\n"
                               "When the beeping has finished, press Enter. Any other key aborts.\r\n",
                               MOTOR_MAX_US);
            } else {
                ec_state = EC_IDLE;
                console_printf("esccal: cancelled\r\n");
            }
        } else if (ec_len < sizeof(ec_buf)) {
            ec_buf[ec_len++] = (char)c;
            console_printf("%c", c);
        } else {
            ec_len = sizeof(ec_buf) + 1;      // too long: will cancel
        }
        return true;
    case EC_HIGH:
        escal_set_all(MOTOR_MIN_US);          // Enter or abort: both go to minimum
        if (c == '\r' || c == '\n') {
            ec_state = EC_LOW;
            ec_since = millis();
            console_printf("esccal: outputs at %u us (zero). The ESCs beep again and save the range.\r\n"
                           "Then UNPLUG THE BATTERY and press q.\r\n", MOTOR_MIN_US);
        } else {
            escal_finish("aborted, outputs at minimum. Unplug the battery, then press q.");
            ec_state = EC_LOW;
        }
        return true;
    case EC_LOW:
        if (c == 'q') {
            ec_state = EC_IDLE;
            motors_all_min();
            console_printf("esccal: done\r\n");
        }
        return true;                          // output stays locked at minimum
    }
    return false;
}

static void escal_tick(uint32_t now)
{
    if (ec_state == EC_CONFIRM && now - ec_since > 30000) {
        ec_state = EC_IDLE;
        console_printf("\r\nesccal: cancelled (no answer in 30 s)\r\n");
    }
    if (ec_state == EC_HIGH && now - ec_since > 60000) {
        escal_set_all(MOTOR_MIN_US);
        ec_state = EC_LOW;
        console_printf("esccal: no Enter within 60 s, outputs at minimum. Unplug the battery, then press q.\r\n");
    }
}

// True once the whole sequence has been typed. Stray bytes (e.g. a modem probe
// from the PC) cannot complete it.
static bool seq_step(const char *seq, unsigned *pos, int c)
{
    *pos = (c == seq[*pos]) ? *pos + 1 : (c == seq[0]);
    if (seq[*pos] == '\0') { *pos = 0; return true; }
    return false;
}

static void handle_key(int c)
{
    static unsigned dfu_pos, mot_pos, cal_pos, rig_pos;
    if (escal_key(c)) return;                 // calibration owns the keyboard while it runs
    if (sdxfer_key(c, arming_armed())) { mode = MODE_PAUSE; return; }   // @L, @G: SD logs over USB
    if (seq_step("DFU!", &dfu_pos, c)) {
        arming_disarm("bootloader");
        motors_enable(false);
        if (watchdog_running()) watchdog_reset_to_bootloader();   // only a reset stops it
        reboot_to_bootloader();
    }
    bool test = seq_step("MOTORS!", &mot_pos, c);
    bool cal  = seq_step("ESCCAL!", &cal_pos, c);
    bool rig  = seq_step("RIG!", &rig_pos, c);
    if ((test || cal || rig) && arming_armed()) { console_printf("disarm first (SwA up)\r\n"); return; }
    if ((test || cal) && rig_active()) {                      // they assume no props
        console_printf("leave rig mode first (q), and take the props off\r\n");
        return;
    }
    if (rig) { motor_test_off("rig mode"); mode = MODE_PAUSE; rig_enter(&ctrl); return; }
    if (rig_key(c, &ctrl, arming_armed())) return;
    if (c == 'l') {                                 // flight log of the last armed run
        if (arming_armed()) console_printf("disarm first (SwA up)\r\n");
        else                flightlog_dump_start(arming_last_disarm());
        return;
    }
    if (c == 'k') {                                 // 250 Hz system identification capture
        if (arming_armed()) console_printf("disarm first (SwA up)\r\n");
        else                flightlog_idcap_dump_start();
        return;
    }
    if (c == 'g') {                                 // raw 1 kHz gyro/accel capture (for the FFT)
        if (arming_armed()) console_printf("disarm first (SwA up)\r\n");
        else                flightlog_raw_dump_start();
        return;
    }
    if (test) { motor_test_on(); return; }
    if (cal)  { escal_start(); return; }
    if (arming_armed() && c && strchr("idfho?", c)) return;             // would disturb the loop
    if (motor_test_key(c)) return;

    switch (c) {
    case 'b': mode = MODE_BODY;  break;
    case 'r': mode = MODE_RAW;   break;
    case 'n': mode = MODE_NOISE; for (int i = 0; i < NUM_IMUS; i++) memset(&noise[i], 0, sizeof(noise[i])); break;
    case 'c': mode = MODE_RC;    break;
    case 'f':
        motors_set_frame_hz(motors_frame_hz() == 400 ? 50 : 400);
        console_printf("motor outputs: %lu Hz frame\r\n", (unsigned long)motors_frame_hz());
        break;
    case 'a': mode = MODE_ATT;   break;
    case 'm': mode = MODE_MIX;   break;
    case 'v': mode = MODE_VBAT;  break;
    case 's': if (!arming_armed()) sd_probe(); break;
    case 'o': if (!arming_armed()) print_odr(); break;
    case 'u': mode = MODE_BARO; baro_ref_n = 0; if (!baro_ok() && !arming_armed()) baro_init(); break;
    case 'p': mode = MODE_PAUSE; console_printf("paused\r\n"); break;
    case 'i': imus_init(); print_status(); break;
    case 'd': debug_dump(); break;
    case 'h': case '?': print_status(); break;
    default: break;
    }
}

// Jump into the STM32 ROM USB bootloader (DFU) without the BOOT button.
// ST's documented method: from the running application, stop USB, peripherals,
// PLLs and interrupts, then jump to the ROM with its own stack pointer.
#define SYSTEM_MEMORY 0x1FF09800u   // H743 ROM bootloader

static void reboot_to_bootloader(void)
{
    console_printf("jumping to DFU bootloader\r\n");
    uint32_t t = millis();
    while (millis() - t < 50) console_task();     // flush the message
    tud_disconnect();
    delay_ms(100);                                 // let the host see the detach

    __disable_irq();
    SysTick->CTRL = 0;
    SCB_DisableICache();

    // Peripherals back to reset state, clocks off.
    RCC->AHB1RSTR |= RCC_AHB1RSTR_USB2OTGFSRST;  RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB2OTGFSRST;
    RCC->APB2RSTR |= RCC_APB2RSTR_SPI1RST | RCC_APB2RSTR_SPI4RST;
    RCC->APB2RSTR &= ~(RCC_APB2RSTR_SPI1RST | RCC_APB2RSTR_SPI4RST);
    RCC->AHB3RSTR |= RCC_AHB3RSTR_SDMMC1RST;     RCC->AHB3RSTR &= ~RCC_AHB3RSTR_SDMMC1RST;
    RCC->AHB3ENR &= ~RCC_AHB3ENR_SDMMC1EN;
    RCC->AHB1ENR &= ~RCC_AHB1ENR_USB2OTGFSEN;
    RCC->APB2ENR &= ~(RCC_APB2ENR_SPI1EN | RCC_APB2ENR_SPI4EN);

    // System clock back to HSI, PLLs and HSE off, prescalers to reset values.
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {}
    RCC->CFGR = 0;
    while ((RCC->CFGR & RCC_CFGR_SWS) != 0) {}
    RCC->D1CFGR = 0; RCC->D2CFGR = 0; RCC->D3CFGR = 0;
    RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON | RCC_CR_HSEON);
    while (RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY | RCC_CR_PLL3RDY | RCC_CR_HSERDY)) {}

    for (unsigned i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFF;
        NVIC->ICPR[i] = 0xFFFFFFFF;
    }
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    __enable_irq();

    const uint32_t *vt = (const uint32_t *)SYSTEM_MEMORY;
    __set_MSP(vt[0]);
    ((void (*)(void))vt[1])();
    while (1) {}
}

// Undo anything the ROM bootloader left running when it jumped here.
static void reset_leftovers(void)
{
    __disable_irq();
    SysTick->CTRL = 0;
    for (unsigned i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFF;
        NVIC->ICPR[i] = 0xFFFFFFFF;
    }
    RCC->AHB1RSTR |= RCC_AHB1RSTR_USB2OTGFSRST;
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB2OTGFSRST;
}

// Why the board must not arm right now, or NULL.
static const char *arm_blocker(void)
{
    if (mt_active || ec_state != EC_IDLE) return "motor test or ESC calibration running";
    if (cal_busy()) return "calibrating";
    for (int i = 0; i < NUM_IMUS; i++)      // which of the two is right is a guess: stay down
        if (imuf_health(&imufusion, i) == IMUF_DISAGREES) return "IMUs disagree";
    if (!imu_used || !att.initialised) return "gyro not calibrated";
    float r, p, y, tr, tp;
    attitude_euler_deg(&att, &r, &p, &y);
    cal_level_trim(&tr, &tp);
    if (fabsf(r - tr) > 25.0f || fabsf(p - tp) > 25.0f) return "tilted more than 25 deg";
    return battery_arm_blocker(console_connected());
}

// 50 Hz: sample the battery and report changes of state.
static void battery_update(uint32_t now)
{
    float v;
    if (!vbat_poll(&v)) return;
    batt_state_t before = battery_state();
    battery_feed(v, now, arming_armed());
    batt_state_t after = battery_state();
    if (after != before)
        console_printf("battery: %s (%.2f V)\r\n", battery_state_str(after), battery_volts());
}

// Arming, then the motor outputs, unless the motor test or ESC calibration owns them.
static void flight_outputs_update(uint32_t now, bool stalled)
{
    if (stalled) arming_disarm("main loop stalled");
    if (arming_armed() && (int32_t)(now - ctrl_ms) > (int32_t)CTRL_STALE_MS) arming_disarm("gyro data lost");

    float tilt = 0;
    if (att.initialised) {
        float r, p, y, tr, tp;
        attitude_euler_deg(&att, &r, &p, &y);
        cal_level_trim(&tr, &tp);
        float level = cosf((r - tr) * 0.017453293f) * cosf((p - tp) * 0.017453293f);
        tilt = acosf(fminf(fmaxf(level, -1.0f), 1.0f)) * 57.29578f;
    }
    // Every mode: a fast roll or pitch can pass the tilt limit before it trips.
    if (arming_armed() && (fabsf(ctrl_out.rate[0]) * 57.29578f > ARM_RATE_MAX_DPS
                           || fabsf(ctrl_out.rate[1]) * 57.29578f > ARM_RATE_MAX_DPS))
        arming_disarm("rotating too fast");
    if (rig_active()) arming_set_tilt_limit(RIG_TILT_MAX_DEG, RIG_TILT_MS);
    else              arming_set_tilt_limit(ARM_TILT_MAX_DEG, ARM_TILT_MS);

    ibus_state_t rc;
    ibus_get(&rc);
    arming_update(&rc, now, arm_blocker(), tilt);
    if (arming_armed()) watchdog_start();          // needed once motors can spin

    arming_motor_us(ctrl_out.motor, motor_cmd);    // mixer order M1..M4 = S1..S4
    if (mt_active || ec_state != EC_IDLE) return;
    motors_enable(true);
    for (unsigned i = 0; i < MOTOR_COUNT; i++) motors_set_us(i, motor_cmd[i]);
}

int main(void)
{
    fault_boot_check();
    reset_leftovers();
    clock_init();
    time_init();
    board_init();
    console_init();
    motors_init();
    ibus_init();
    vbat_init();
    __enable_irq();
    if (watchdog_take_bootloader_request()) reboot_to_bootloader();
    static const bool no_imus[NUM_IMUS];
    if (!fault_safe_mode()) imus_init();
    else imuf_init(&imufusion, no_imus);
    baro_init();
    if (!fault_safe_mode()) sdlog_prepare();      // before the gyro calibration: it blocks
    bool imu_ok[NUM_IMUS] = { imus[0].ok, imus[1].ok };
    cal_boot_start(imu_ok);
    attitude_init(&att, ATT_KP);
    attitude_init(&att2, ATT_KP);
    acc_lpf_init();
    controller_init(&ctrl, 1000);

    bool was_connected = false;
    uint32_t last_ms = millis();
    uint32_t last_print = last_ms, last_noise = last_ms, last_led = last_ms;

    while (1) {
        watchdog_feed();
        console_task();

        bool conn = console_connected();
        if (conn && !was_connected && !arming_armed()) {
            delay_ms(50);              // let the terminal settle
            print_status();
        }
        if (!conn && was_connected) {
            if (ec_state != EC_IDLE) escal_finish("USB disconnected");
            motor_test_off("USB disconnected");
        }
        was_connected = conn;

        int c = console_getc();
        if (c >= 0) handle_key(c);

        baro_task(millis());                              // every pass: the I2C bytes need quick service
        sdlog_poll(millis());
        sdxfer_poll(console_connected(), arming_armed());
        uint32_t now = millis();
        if (now == last_ms) continue;
        last_ms = now;
        bool stalled = motors_heartbeat();
        if (mt_spin >= 0 && (int32_t)(now - mt_until) >= 0) motor_test_stop_spin("3 s done");
        vib_tick();
        escal_tick(now);
        static bool healthy;
        if (!healthy && now > 5000) { healthy = true; fault_mark_healthy(); }

        // 1 kHz: read both IMUs, back to back so that their samples are as close in time as they
        // can be, then use them
        icm_sample_t smp[NUM_IMUS];
        bool got[NUM_IMUS] = { false };
        sdlog_tick_t tick = { 0 };
        for (int i = 0; i < NUM_IMUS; i++) {
            if (!imus[i].ok) continue;
            // A chip that stopped answering costs a 2 ms timeout per try: leave it alone in flight.
            if (arming_armed() && imuf_health(&imufusion, i) == IMUF_NO_REPLY) continue;
            uint32_t t_us = micros();
            got[i] = icm_read(&imus[i], &smp[i]);
            if (!got[i]) {
                win[i].read_errors++;
                noise[i].read_errors++;
                continue;
            }
            tick_add(&tick, i, &imus[i].map, &smp[i], t_us);
            imu_reads[i]++;
            if (!smp[i].fresh) imu_stale[i]++;
        }

        imuf_in_t in[NUM_IMUS] = { 0 };
        for (int i = 0; i < NUM_IMUS; i++) {
            if (!got[i]) continue;
            const icm_sample_t *s = &smp[i];
            accumulate(&win[i], s);
            accumulate(&noise[i], s);
            if (i == 0) vib_sample(s);
            icm_sample_t c = *s;                        // level trim in IMU1's axes
            imuf_align(i, s->accel_g, c.accel_g);
            cal_feed(i, &c);
            in[i].got = true;
            in[i].fresh = s->fresh;
            for (int k = 0; k < 3; k++) {
                in[i].raw[k] = s->gyro_raw[k];
                in[i].raw[3 + k] = s->accel_raw[k];
                in[i].accel[k] = s->accel_g[k];
            }
            in[i].calibrated = cal_gyro_ready(i);
            if (in[i].calibrated) cal_correct_gyro(i, s->gyro_dps, in[i].gyro);
        }

        // Both IMUs averaged, or the one that works.
        float g[3], acc[3];
        imuf_health_t before[NUM_IMUS];
        for (int i = 0; i < NUM_IMUS; i++) before[i] = imuf_health(&imufusion, i);
        imu_used = imuf_step(&imufusion, in, arming_armed(), g, acc);
        tick.flags |= (uint8_t)(imu_used << 4);
        for (int i = 0; i < NUM_IMUS; i++) {
            imuf_health_t h = imuf_health(&imufusion, i);
            if (h != before[i]) console_printf("IMU%d: %s\r\n", i + 1, imuf_health_str(h));
            if (h != IMUF_OK && h != IMUF_DISAGREES) cal_abort(i);    // also one started since
        }

        float log_gyro[3], log_raw[3];
        if (imu_used) {
            float af[3], gn[3];
            if ((uint32_t)(now - gnotch_ms) >= 10u) {            // follow the throttle
                gnotch_ms = now;
                float f1 = notch_f1_from_thr(stick_thr_us);
                for (int h = 0; h < NOTCH_N; h++)
                    if (fabsf(gnotch[h].f - f1 * (h + 1)) > 0.3f) {
                        notch_set(&gnotch[h], f1 * (h + 1), 1000.0f);
                        float *dst = (float *)&gnotch2[h];            // same coefficients, own state
                        const float *src = (const float *)&gnotch[h];
                        for (int i = 0; i < 5; i++) dst[i] = src[i];
                        gnotch2[h].f = gnotch[h].f;
                    }
            }
            for (int a = 0; a < 3; a++) {
                gn[a] = g[a];
                for (int h = 0; h < NOTCH_N; h++) gn[a] = notch_apply(&gnotch[h], a, gn[a]);
            }
            if (gres.f == 0.0f) notch_set(&gres, NOTCH_RES_HZ, 1000.0f);
            for (int a = 0; a < 2; a++) gn[a] = notch_apply(&gres, a, gn[a]);
            att.kp = raw_thr_us >= ATT_KP_FLIGHT_US ? ATT_KP_FLIGHT : ATT_KP;
            acc_lpf_apply(0, acc, af);
            attitude_update(&att, gn, af, 0.001f);
            facc_add(acc, att.accel_used);
            for (int k = 0; k < 3; k++) acc_body_g[k] = acc[k];
            if (raw_cap) flightlog_raw_add(g, acc, raw_thr_us, gn[1]);
            controller_step(gn);
            for (int a = 0; a < 3; a++) { log_gyro[a] = gn[a]; log_raw[a] = g[a]; }
            if (raw_cap) flightlog_idcap_add(g, acc, raw_thr_us, motor_cmd, &ctrl_out);
        }

        // IMU2 on its own: a second opinion for the flight log.
        if (got[1] && in[1].calibrated) {
            float g2[3], a2[3], af2[3], g2n[3];
            imuf_align(1, in[1].gyro, g2);
            imuf_align(1, in[1].accel, a2);
            acc_lpf_apply(1, a2, af2);
            for (int a = 0; a < 3; a++) {
                g2n[a] = g2[a];
                for (int h = 0; h < NOTCH_N; h++) g2n[a] = notch_apply(&gnotch2[h], a, g2n[a]);
            }
            att2.kp = raw_thr_us >= ATT_KP_FLIGHT_US ? ATT_KP_FLIGHT : ATT_KP;
            attitude_update(&att2, g2n, af2, 0.001f);
        }

        if (imu_used) sd_log_step(log_gyro, log_raw, acc, &tick);

        if (now % 20 == 0) battery_update(now);
        rig_dump_tick();
        flightlog_dump_tick();
        flight_outputs_update(now, stalled);
        sd_log_update(now);

        if ((mode == MODE_BODY || mode == MODE_RAW) && now - last_print >= 100) {
            last_print = now;
            print_stream();
        }
        if (mode == MODE_RC && now - last_print >= 100) {
            last_print = now;
            print_rc();
        }
        if (mode == MODE_ATT && now - last_print >= 100) {
            last_print = now;
            print_attitude();
        }
        if (mode == MODE_VBAT && now - last_print >= 200) {
            last_print = now;
            console_printf("battery %6.2f V  (%s)\r\n", battery_volts(), battery_state_str(battery_state()));
        }
        if (mode == MODE_BARO && now - last_print >= 200) {
            last_print = now;
            print_baro();
        }
        if (mode == MODE_MIX && now - last_print >= 100) {
            last_print = now;
            print_mix();
        }
        if (now % 10 == 0) {                             // 100 Hz: radio switch triggers
            ibus_state_t rc;
            ibus_get(&rc);
            if (arming_armed()) cal_rc_reset();          // no calibration with motors live
            else cal_rc_update(&rc, now);
        }
        if (mode == MODE_NOISE && now - last_noise >= 1000) {
            last_noise = now;
            print_noise();
        }

        // LEDs: red = all IMUs OK; blue = heartbeat: 1 Hz normal, 4 Hz while
        // calibrating, 10 Hz when armed or if an IMU failed.
        bool all_ok = imuf_health(&imufusion, 0) == IMUF_OK && imuf_health(&imufusion, 1) == IMUF_OK;
        // Red LED: on = IMUs OK; blinking = battery low (slow) or critical (fast).
        batt_state_t batt = battery_state();
        gpio_write(LED_GREEN_PORT, LED_GREEN_PIN,
                   batt < BATT_LOW ? all_ok : (now / (batt == BATT_LOW ? 250u : 60u)) & 1u);
        uint32_t period = (!all_ok || arming_armed()) ? 50u : cal_busy() ? 125u : 500u;
        if (now - last_led >= period) {
            last_led = now;
            gpio_toggle(LED_BLUE_PORT, LED_BLUE_PIN);
        }
    }
}
