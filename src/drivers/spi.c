#include "spi.h"
#include "time.h"

void spi_init(SPI_TypeDef *spi, unsigned div)
{
    spi->CR1 = 0;                                  // disabled while configuring
    // Internal SS must read inactive (SSI=1) before MASTER is set, or the SPI
    // raises a mode fault (MODF) and refuses to start transfers.
    spi->CR1 = SPI_CR1_SSI;
    spi->CFG1 = (div << SPI_CFG1_MBR_Pos)
              | (7u << SPI_CFG1_DSIZE_Pos)         // 8-bit frames
              | (0u << SPI_CFG1_FTHLV_Pos);        // 1 frame per FIFO event
    spi->CFG2 = SPI_CFG2_MASTER
              | SPI_CFG2_SSM                       // CS driven as GPIO
              | SPI_CFG2_CPOL | SPI_CFG2_CPHA      // mode 3
              | SPI_CFG2_AFCNTR;                   // keep SCK idle-high when disabled
    spi->IFCR = SPI_IFCR_MODFC | SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC
              | SPI_IFCR_UDRC | SPI_IFCR_TIFREC | SPI_IFCR_TSERFC | SPI_IFCR_SUSPC;
}

void spi_set_div(SPI_TypeDef *spi, unsigned div)
{
    spi->CR1 &= ~SPI_CR1_SPE;
    spi->CFG1 = (spi->CFG1 & ~SPI_CFG1_MBR) | (div << SPI_CFG1_MBR_Pos);
}

bool spi_transfer(SPI_TypeDef *spi, const uint8_t *tx, uint8_t *rx, size_t n)
{
    bool ok = true;
    size_t ti = 0, ri = 0;
    uint32_t start = micros();

    spi->CR2 = n;                                  // TSIZE
    spi->CR1 |= SPI_CR1_SPE;
    spi->CR1 |= SPI_CR1_CSTART;

    while (ri < n) {
        uint32_t sr = spi->SR;
        if (ti < n && (sr & SPI_SR_TXP)) {
            *(volatile uint8_t *)&spi->TXDR = tx ? tx[ti] : 0x00;
            ti++;
        }
        if (sr & SPI_SR_RXP) {
            uint8_t b = *(volatile uint8_t *)&spi->RXDR;
            if (rx) rx[ri] = b;
            ri++;
        }
        if (micros() - start > 2000) { ok = false; break; }
    }

    if (ok) {
        while (!(spi->SR & SPI_SR_EOT)) {
            if (micros() - start > 2000) { ok = false; break; }
        }
    }

    spi->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
    spi->CR1 &= ~SPI_CR1_SPE;
    return ok;
}
