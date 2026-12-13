// ICM42688-P / ICM42605 driver (shared register map, bank 0 only).
// Polled register reads; no FIFO or interrupt yet.
#pragma once
#include "stm32h7xx.h"
#include <stdbool.h>
#include <stdint.h>

// Chip axes -> body axes (FRD: x forward, y right, z down).
// body[i] = sign[i] * chip[axis[i]]
typedef struct {
    uint8_t axis[3];
    int8_t  sign[3];
} imu_axis_map_t;

// Matek H743-SLIM V3, measured on the bench (flat: chip z reads +1 g;
// nose up: IMU1 chip +x, IMU2 chip -y read +1 g). These differ from ArduPilot's
// hwdef rotations by a 180 deg pitch.
// IMU1 (SPI1): body = ( x, -y, -z)
#define AXIS_MAP_MATEK_V3_IMU1  { {0, 1, 2}, { 1, -1, -1} }
// IMU2 (SPI4): body = (-y, -x, -z)
#define AXIS_MAP_MATEK_V3_IMU2  { {1, 0, 2}, {-1, -1, -1} }

typedef struct {
    const char    *name;          // set from WHO_AM_I by icm_init
    SPI_TypeDef   *spi;
    GPIO_TypeDef  *cs_port;
    unsigned       cs_pin;
    imu_axis_map_t map;

    // filled by icm_init
    uint8_t whoami;
    bool    ok;
} icm_dev_t;

typedef struct {
    int16_t accel_raw[3];   // chip axes, LSB
    int16_t gyro_raw[3];    // chip axes, LSB
    int16_t temp_raw;
    float   accel_g[3];     // body axes, g
    float   gyro_dps[3];    // body axes, deg/s
    float   temp_c;
    bool    fresh;          // the chip has put out a new sample since the last read
} icm_sample_t;

#define ICM42688P_WHOAMI 0x47
#define ICM42605_WHOAMI  0x42

// Resets the chip, checks WHO_AM_I, sets +-16 g / +-2000 dps at 1 kHz.
bool icm_init(icm_dev_t *dev);
bool icm_read(icm_dev_t *dev, icm_sample_t *out);
// Reads (and so clears) the data-ready flag: true if a sample arrived since it was last read.
bool icm_data_ready(icm_dev_t *dev);

// Debug: raw SPI transfer of [reg|0x80, 0...], n+1 bytes into rx.
bool icm_debug_read(icm_dev_t *dev, uint8_t reg, uint8_t *rx, unsigned n);
