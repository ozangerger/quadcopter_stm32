#include "i2c.h"
#include "board.h"
#include "gpio.h"
#include "time.h"

#define BUS I2C2

static struct {
    i2c_state_t state;
    uint8_t addr;
    const uint8_t *wr; size_t nw, wi;
    uint8_t *rd; size_t nr, ri;
    bool reading;
    uint32_t t0;
} x;

// A reset in the middle of a transfer can leave a device holding SDA low. Clock SCL up to 9 times
// until it lets go, then give a STOP (SDA low to high while SCL is high).
static void bus_recover(void)
{
    GPIOB->OTYPER |= (1u << 10) | (1u << 11);
    GPIOB->PUPDR  |= (1u << 20) | (1u << 22);
    gpio_write(GPIOB, 10, true);
    gpio_write(GPIOB, 11, true);
    gpio_config(GPIOB, 10, GPIO_OUT, 0, GPIO_SPEED_LOW);
    gpio_config(GPIOB, 11, GPIO_OUT, 0, GPIO_SPEED_LOW);
    GPIOB->OTYPER |= (1u << 10) | (1u << 11);
    GPIOB->PUPDR  |= (1u << 20) | (1u << 22);
    delay_us(10);
    for (int i = 0; i < 9 && !(GPIOB->IDR & (1u << 11)); i++) {
        gpio_write(GPIOB, 10, false); delay_us(10);
        gpio_write(GPIOB, 10, true);  delay_us(10);
    }
    gpio_write(GPIOB, 11, false); delay_us(10);
    gpio_write(GPIOB, 10, true);  delay_us(10);
    gpio_write(GPIOB, 11, true);  delay_us(10);
}

void i2c_init(void)
{
    RCC->APB1LENR |= RCC_APB1LENR_I2C2EN;
    bus_recover();
    // Open drain with the internal pull-up as a help (the board has its own pull-ups).
    gpio_config(GPIOB, 10, GPIO_AF, 4, GPIO_SPEED_MED);
    gpio_config(GPIOB, 11, GPIO_AF, 4, GPIO_SPEED_MED);
    GPIOB->OTYPER |= (1u << 10) | (1u << 11);       // gpio_config clears OTYPER
    GPIOB->PUPDR  |= (1u << 20) | (1u << 22);       // pull-up
    BUS->CR1 = 0;
    // I2C kernel clock = PCLK1 100 MHz: PRESC 9 -> 10 MHz (100 ns), SCL = 100 ticks = 100 kHz.
    BUS->TIMINGR = (9u << I2C_TIMINGR_PRESC_Pos) | (3u << I2C_TIMINGR_SCLDEL_Pos)
                 | (2u << I2C_TIMINGR_SDADEL_Pos) | (0x2Fu << I2C_TIMINGR_SCLH_Pos)
                 | (0x31u << I2C_TIMINGR_SCLL_Pos);
    BUS->CR1 = I2C_CR1_PE;
    x.state = I2C_IDLE;
}

static void abort_xfer(void)
{
    BUS->CR1 &= ~I2C_CR1_PE;                        // resets the state machine and the flags
    __DSB();
    BUS->CR1 |= I2C_CR1_PE;
    x.state = I2C_ERR;
}

bool i2c_begin(uint8_t addr7, const uint8_t *wr, size_t nw, uint8_t *rd, size_t nr)
{
    if (x.state == I2C_BUSY || (nw == 0 && nr == 0) || nw > 255 || nr > 255) return false;
    if (BUS->ISR & I2C_ISR_BUSY) { abort_xfer(); x.state = I2C_IDLE; return false; }
    x.addr = addr7; x.wr = wr; x.nw = nw; x.wi = 0; x.rd = rd; x.nr = nr; x.ri = 0;
    x.t0 = micros();
    x.state = I2C_BUSY;
    BUS->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
    if (nw) {
        x.reading = false;
        BUS->CR2 = ((uint32_t)addr7 << 1) | ((uint32_t)nw << I2C_CR2_NBYTES_Pos)
                 | (nr ? 0 : I2C_CR2_AUTOEND) | I2C_CR2_START;
    } else {
        x.reading = true;
        BUS->CR2 = ((uint32_t)addr7 << 1) | I2C_CR2_RD_WRN | ((uint32_t)nr << I2C_CR2_NBYTES_Pos)
                 | I2C_CR2_AUTOEND | I2C_CR2_START;
    }
    return true;
}

i2c_state_t i2c_poll(void)
{
    if (x.state == I2C_OK || x.state == I2C_ERR) {
        i2c_state_t r = x.state;
        x.state = I2C_IDLE;
        return r;
    }
    if (x.state != I2C_BUSY) return x.state;

    uint32_t isr = BUS->ISR;
    if (isr & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO) || micros() - x.t0 > 20000) {
        abort_xfer();
        i2c_state_t r = x.state;
        x.state = I2C_IDLE;
        return r;
    }
    if (!x.reading) {
        if ((isr & I2C_ISR_TXIS) && x.wi < x.nw) BUS->TXDR = x.wr[x.wi++];
        if (x.wi == x.nw && (isr & I2C_ISR_TC) && x.nr) {          // repeated start, read phase
            x.reading = true;
            BUS->CR2 = ((uint32_t)x.addr << 1) | I2C_CR2_RD_WRN | ((uint32_t)x.nr << I2C_CR2_NBYTES_Pos)
                     | I2C_CR2_AUTOEND | I2C_CR2_START;
        }
    } else if ((isr & I2C_ISR_RXNE) && x.ri < x.nr) {
        x.rd[x.ri++] = (uint8_t)BUS->RXDR;
    }
    if (isr & I2C_ISR_STOPF) {
        BUS->ICR = I2C_ICR_STOPCF;
        bool done = x.reading ? x.ri == x.nr : x.wi == x.nw;
        x.state = I2C_IDLE;
        return done ? I2C_OK : I2C_ERR;
    }
    return I2C_BUSY;
}

bool i2c_xfer_blocking(uint8_t addr7, const uint8_t *wr, size_t nw, uint8_t *rd, size_t nr)
{
    if (!i2c_begin(addr7, wr, nw, rd, nr)) return false;
    uint32_t t = micros();
    while (micros() - t < 50000) {
        i2c_state_t s = i2c_poll();
        if (s == I2C_OK) return true;
        if (s == I2C_ERR) return false;
    }
    abort_xfer();
    x.state = I2C_IDLE;
    return false;
}
