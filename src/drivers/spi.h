// Blocking SPI master (H7 SPI IP), 8-bit frames, mode 3.
#pragma once
#include "stm32h7xx.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Divider codes for spi_init: kernel clock (100 MHz) / 2^(code+1)
enum {
    SPI_DIV_2 = 0, SPI_DIV_4, SPI_DIV_8, SPI_DIV_16,
    SPI_DIV_32, SPI_DIV_64, SPI_DIV_128, SPI_DIV_256,
};

void spi_init(SPI_TypeDef *spi, unsigned div);
void spi_set_div(SPI_TypeDef *spi, unsigned div);

// Full-duplex transfer of n bytes. tx may be NULL (sends 0x00),
// rx may be NULL (discards). Returns false on timeout.
bool spi_transfer(SPI_TypeDef *spi, const uint8_t *tx, uint8_t *rx, size_t n);
