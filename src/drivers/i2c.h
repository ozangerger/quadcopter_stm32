// I2C2 master (PB10 SCL, PB11 SDA, the on-board DPS310). Polled, never blocks the control
// loop: i2c_begin() starts a transfer, i2c_poll() moves it along (call every loop pass).
// 100 kHz; a byte takes ~90 us, and the peripheral stretches the clock while it waits for us.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { I2C_IDLE, I2C_BUSY, I2C_OK, I2C_ERR } i2c_state_t;

void i2c_init(void);
// Write `nw` bytes (may be 0), then without a stop read `nr` bytes (may be 0) after a
// repeated start. Both buffers must stay valid until the transfer is done.
bool i2c_begin(uint8_t addr7, const uint8_t *wr, size_t nw, uint8_t *rd, size_t nr);
// Advances the transfer. I2C_OK / I2C_ERR are returned once, then it is I2C_IDLE again.
i2c_state_t i2c_poll(void);
// Blocking helper for start-up code only (up to `timeout_ms`).
bool i2c_xfer_blocking(uint8_t addr7, const uint8_t *wr, size_t nw, uint8_t *rd, size_t nr);
