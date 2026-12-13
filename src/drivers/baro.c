#include "baro.h"
#include "i2c.h"
#include "time.h"
#include <math.h>

#define ADDR 0x76

// Pressure 32 Hz at 8x oversampling (one measurement 27 ms), temperature 4 Hz at 1x. No shifts
// are needed up to 8x. Scale factors from the datasheet table.
#define KP_8X 7864320.0f
#define KT_1X 524288.0f

static bool ok;
static float c0, c1, c00, c10, c01, c11, c20, c21, c30;
static float t_raw_sc;                 // latest temperature, scaled
static uint8_t buf[9];
static bool pending, want_data;
static uint8_t rdy;
baro_dbg_t baro_dbg;
static uint32_t last_start;
static bool cfg_wanted, cfg_reading, cfg_done, cfg_good;
static uint8_t cfg_reg[4];

static bool wr(uint8_t reg, uint8_t v)
{
    uint8_t d[2] = { reg, v };
    return i2c_xfer_blocking(ADDR, d, 2, NULL, 0);
}
static bool rd(uint8_t reg, uint8_t *out, size_t n)
{
    return i2c_xfer_blocking(ADDR, &reg, 1, out, n);
}
static int32_t sx(uint32_t v, int bits)
{
    return (int32_t)(v << (32 - bits)) >> (32 - bits);
}

static bool baro_try(void);

bool baro_init(void)
{
    for (int i = 0; i < 3; i++) {                  // a device mid-transfer after a reset may need a second go
        if (baro_try()) return true;
        delay_ms(20);
    }
    return false;
}

static bool baro_try(void)
{
    ok = false;
    i2c_init();
    uint8_t id;
    if (!rd(0x0D, &id, 1) || id != 0x10) return false;       // product and revision ID
    wr(0x0C, 0x89);                                          // soft reset
    delay_ms(50);
    uint8_t st = 0;
    for (int i = 0; i < 20; i++) {                           // COEF_RDY (bit 7) and SENSOR_RDY (bit 6)
        if (rd(0x08, &st, 1) && (st & 0xC0) == 0xC0) break;
        delay_ms(10);
    }
    if ((st & 0xC0) != 0xC0) return false;
    uint8_t c[18], src;
    if (!rd(0x10, c, 18) || !rd(0x28, &src, 1)) return false;
    c0  = sx(((uint32_t)c[0] << 4) | (c[1] >> 4), 12);
    c1  = sx((((uint32_t)c[1] & 0x0F) << 8) | c[2], 12);
    c00 = sx(((uint32_t)c[3] << 12) | ((uint32_t)c[4] << 4) | (c[5] >> 4), 20);
    c10 = sx((((uint32_t)c[5] & 0x0F) << 16) | ((uint32_t)c[6] << 8) | c[7], 20);
    c01 = sx(((uint32_t)c[8] << 8) | c[9], 16);
    c11 = sx(((uint32_t)c[10] << 8) | c[11], 16);
    c20 = sx(((uint32_t)c[12] << 8) | c[13], 16);
    c21 = sx(((uint32_t)c[14] << 8) | c[15], 16);
    c30 = sx(((uint32_t)c[16] << 8) | c[17], 16);
    uint8_t tmp_ext = src & 0x80;                            // temperature sensor the coefficients belong to
    // PRS_CFG: rate 32/s (101) | 8x (0011). TMP_CFG: rate 4/s (010) | 1x (000).
    if (!wr(0x06, (5u << 4) | 3u) || !wr(0x07, tmp_ext | (2u << 4)) || !wr(0x09, 0x00)) return false;
    if (!wr(0x08, 0x07)) return false;                       // continuous pressure and temperature
    t_raw_sc = 0;
    pending = want_data = false;
    cfg_wanted = cfg_reading = cfg_done = false;
    last_start = millis();
    ok = true;
    return true;
}

bool baro_ok(void) { return ok; }

// Two steps, because reading the data registers clears the ready flags: first MEAS_CFG
// (every 5 ms), and only when it says a pressure or temperature value is new, the six data bytes.
bool baro_poll(float *pa, float *temp_c)
{
    if (!ok) return false;
    i2c_state_t s = i2c_poll();
    if (!pending) {
        if (millis() - last_start >= 5) {
            static const uint8_t reg_status = 0x08, reg_data = 0x00, reg_cfg = 0x06;
            if (cfg_wanted && !want_data) {
                if (i2c_begin(ADDR, &reg_cfg, 1, cfg_reg, 4)) {
                    pending = cfg_reading = true;
                    cfg_wanted = false;
                    last_start = millis();
                }
                return false;
            }
            bool ok_start = want_data ? i2c_begin(ADDR, &reg_data, 1, buf, 6)
                                      : i2c_begin(ADDR, &reg_status, 1, buf, 1);
            if (ok_start) { pending = true; last_start = millis(); }
        }
        return false;
    }
    if (s == I2C_BUSY || s == I2C_IDLE) return false;
    pending = false;
    if (cfg_reading) {
        cfg_reading = false;
        cfg_done = true;
        cfg_good = s == I2C_OK;
        if (cfg_good) baro_dbg.ok++; else baro_dbg.err++;
        return false;
    }
    if (s != I2C_OK) { baro_dbg.err++; want_data = false; return false; }
    baro_dbg.ok++;
    if (!want_data) {
        rdy = buf[0];
        want_data = (rdy & 0x30) != 0;                       // PRS_RDY (bit 4), TMP_RDY (bit 5)
        last_start = millis() - 5;                           // go straight on to the data
        return false;
    }
    want_data = false;
    for (int i = 0; i < 6; i++) baro_dbg.raw[i] = buf[i];
    baro_dbg.raw[8] = rdy;
    if (rdy & 0x20) t_raw_sc = (float)sx(((uint32_t)buf[3] << 16) | ((uint32_t)buf[4] << 8) | buf[5], 24) / KT_1X;
    if (temp_c) *temp_c = c0 * 0.5f + c1 * t_raw_sc;
    if (!(rdy & 0x10) || t_raw_sc == 0) return false;        // need a temperature before the first pressure
    float p = (float)sx(((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2], 24) / KP_8X;
    *pa = c00 + p * (c10 + p * (c20 + p * c30)) + t_raw_sc * c01 + t_raw_sc * p * (c11 + p * c21);
    return true;
}

void baro_request_cfg(void)
{
    cfg_wanted = true;
    cfg_done = false;
}

bool baro_take_cfg(uint8_t out[4], bool *ok_out)
{
    if (!cfg_done) return false;
    cfg_done = false;
    for (int i = 0; i < 4; i++) out[i] = cfg_reg[i];
    *ok_out = cfg_good;
    return true;
}

float baro_height_m(float pa, float p0)
{
    return 44330.0f * (1.0f - powf(pa / p0, 1.0f / 5.255f));
}
