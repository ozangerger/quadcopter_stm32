#include "icm426xx.h"
#include "gpio.h"
#include "spi.h"
#include "time.h"

// Bank 0 registers
#define REG_DEVICE_CONFIG  0x11
#define REG_TEMP_DATA1     0x1D   // TEMP, ACCEL X/Y/Z, GYRO X/Y/Z follow: 14 bytes, big-endian
#define REG_INT_STATUS     0x2D   // bit 3: data ready, cleared by reading; 0x2B-0x2C lie between
#define REG_PWR_MGMT0      0x4E
#define REG_GYRO_CONFIG0   0x4F
#define REG_ACCEL_CONFIG0  0x50
#define REG_WHO_AM_I       0x75
#define REG_BANK_SEL       0x76

#define ACCEL_LSB_PER_G    2048.0f   // +-16 g
#define GYRO_LSB_PER_DPS   16.4f     // +-2000 dps
#define INT_DATA_RDY       0x08

static void cs(icm_dev_t *d, bool active)
{
    gpio_write(d->cs_port, d->cs_pin, !active);
}

static bool write_reg(icm_dev_t *d, uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { reg & 0x7F, val };
    cs(d, true);
    bool ok = spi_transfer(d->spi, tx, NULL, 2);
    cs(d, false);
    delay_us(2);
    return ok;
}

static bool read_regs(icm_dev_t *d, uint8_t reg, uint8_t *buf, unsigned n)
{
    uint8_t tx[24] = { reg | 0x80 };
    uint8_t rx[24];
    if (n > sizeof(rx) - 1) return false;
    cs(d, true);
    bool ok = spi_transfer(d->spi, tx, rx, n + 1);
    cs(d, false);
    for (unsigned i = 0; i < n; i++) buf[i] = rx[i + 1];
    return ok;
}

static void rotate(const imu_axis_map_t *m, const float in[3], float out[3])
{
    for (int i = 0; i < 3; i++) out[i] = m->sign[i] * in[m->axis[i]];
}

bool icm_init(icm_dev_t *d)
{
    d->ok = false;
    d->whoami = 0;
    cs(d, false);
    delay_ms(10);

    write_reg(d, REG_BANK_SEL, 0);
    write_reg(d, REG_DEVICE_CONFIG, 0x01);     // soft reset
    delay_ms(2);

    if (!read_regs(d, REG_WHO_AM_I, &d->whoami, 1)) return false;
    // Same register map on both; Matek V3 boards have shipped with either chip.
    if (d->whoami != ICM42688P_WHOAMI && d->whoami != ICM42605_WHOAMI) return false;
    d->name = (d->whoami == ICM42688P_WHOAMI) ? "ICM42688P" : "ICM42605";

    write_reg(d, REG_GYRO_CONFIG0, 0x06);      // FS 2000 dps, ODR 1 kHz
    write_reg(d, REG_ACCEL_CONFIG0, 0x06);     // FS 16 g, ODR 1 kHz
    write_reg(d, REG_PWR_MGMT0, 0x0F);         // gyro + accel low-noise mode
    delay_ms(50);                              // gyro start-up time

    uint8_t pwr = 0;
    read_regs(d, REG_PWR_MGMT0, &pwr, 1);
    d->ok = (pwr == 0x0F);
    return d->ok;
}

bool icm_read(icm_dev_t *d, icm_sample_t *s)
{
    uint8_t b[REG_INT_STATUS - REG_TEMP_DATA1 + 1];   // data, then the status, in one burst
    if (!read_regs(d, REG_TEMP_DATA1, b, sizeof(b))) return false;
    s->fresh = b[sizeof(b) - 1] & INT_DATA_RDY;

    s->temp_raw = (int16_t)((b[0] << 8) | b[1]);
    for (int i = 0; i < 3; i++) {
        s->accel_raw[i] = (int16_t)((b[2 + 2 * i] << 8) | b[3 + 2 * i]);
        s->gyro_raw[i]  = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
    }

    float a[3], g[3];
    for (int i = 0; i < 3; i++) {
        a[i] = s->accel_raw[i] / ACCEL_LSB_PER_G;
        g[i] = s->gyro_raw[i] / GYRO_LSB_PER_DPS;
    }
    rotate(&d->map, a, s->accel_g);
    rotate(&d->map, g, s->gyro_dps);
    s->temp_c = s->temp_raw / 132.48f + 25.0f;
    return true;
}

bool icm_data_ready(icm_dev_t *d)
{
    uint8_t st = 0;
    return read_regs(d, REG_INT_STATUS, &st, 1) && (st & INT_DATA_RDY);
}

bool icm_debug_read(icm_dev_t *d, uint8_t reg, uint8_t *rx, unsigned n)
{
    uint8_t tx[16] = { reg | 0x80 };
    if (n > 15) return false;
    cs(d, true);
    bool ok = spi_transfer(d->spi, tx, rx, n + 1);
    cs(d, false);
    return ok;
}
