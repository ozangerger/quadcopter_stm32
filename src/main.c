// IMU bench test: reads both IMUs at 1 kHz and streams them over USB.
//
// Console keys:
//   b  body-axis stream, 10 Hz (default)    r  raw chip-axis stream, 10 Hz
//   n  noise/bias stats every 1 s           p  pause output
//   i  re-initialise IMUs                   h  help
//   d  raw SPI register dump
//   DFU!  (typed exactly) reboot into the DFU bootloader for flashing
#include "board.h"
#include "clock.h"
#include "console.h"
#include "gpio.h"
#include "time.h"
#include "drivers/icm426xx.h"
#include "drivers/spi.h"
#include "fault.h"
#include <math.h>
#include <string.h>

static icm_dev_t imus[2] = {
    { .name = "ICM42688P", .spi = IMU1_SPI, .cs_port = IMU1_CS_PORT, .cs_pin = IMU1_CS_PIN,
      .whoami_expected = ICM42688P_WHOAMI, .map = AXIS_MAP_YAW_180 },
    { .name = "ICM42605",  .spi = IMU2_SPI, .cs_port = IMU2_CS_PORT, .cs_pin = IMU2_CS_PIN,
      .whoami_expected = ICM42605_WHOAMI,  .map = AXIS_MAP_YAW_270 },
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

typedef enum { MODE_BODY, MODE_RAW, MODE_NOISE, MODE_PAUSE } out_mode_t;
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
        console_printf("  IMU%d %-9s WHO_AM_I 0x%02X (expect 0x%02X) -> %s\r\n",
                       i + 1, imus[i].name, imus[i].whoami, imus[i].whoami_expected,
                       imus[i].ok ? "OK" : "FAIL");
    }
    console_printf("Keys: b body  r raw  n noise  p pause  i re-init  d dump  h help  (DFU! = bootloader)\r\n"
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

static void handle_key(int c)
{
    // Bootloader entry needs the exact sequence "DFU!" so stray bytes (e.g. a
    // modem probe from the PC) cannot trigger it.
    static const char seq[] = "DFU!";
    static unsigned seq_pos;
    seq_pos = (c == seq[seq_pos]) ? seq_pos + 1 : (c == seq[0]);
    if (seq[seq_pos] == '\0') reboot_to_bootloader();

    switch (c) {
    case 'b': mode = MODE_BODY;  break;
    case 'r': mode = MODE_RAW;   break;
    case 'n': mode = MODE_NOISE; for (int i = 0; i < NUM_IMUS; i++) memset(&noise[i], 0, sizeof(noise[i])); break;
    case 'p': mode = MODE_PAUSE; console_printf("paused\r\n"); break;
    case 'i': imus_init(); print_status(); break;
    case 'd': debug_dump(); break;
    case 'h': case '?': print_status(); break;
    default: break;
    }
}

// Reboot into the STM32 ROM USB bootloader (DFU) without the BOOT button.
// A flag in .noinit RAM survives the reset; main() checks it before any setup.
#define BOOTLOADER_MAGIC 0xB007B007u
#define SYSTEM_MEMORY    0x1FF09800u   // H743 ROM bootloader
static uint32_t bootloader_request __attribute__((section(".noinit")));

static void reboot_to_bootloader(void)
{
    console_printf("rebooting to DFU bootloader\r\n");
    uint32_t t = millis();
    while (millis() - t < 50) console_task();     // flush the message
    bootloader_request = BOOTLOADER_MAGIC;
    __DSB();
    NVIC_SystemReset();
}

static void check_bootloader_request(void)
{
    if (bootloader_request != BOOTLOADER_MAGIC) return;
    bootloader_request = 0;
    // Chip is fresh out of reset here: jump straight into the ROM.
    // SystemInit pointed VTOR at our flash; the ROM's USB interrupts must use
    // the ROM's own vector table instead.
    __disable_irq();
    const uint32_t *vt = (const uint32_t *)SYSTEM_MEMORY;
    SCB->VTOR = SYSTEM_MEMORY;
    __DSB();
    __ISB();
    __enable_irq();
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

int main(void)
{
    check_bootloader_request();
    fault_boot_check();
    reset_leftovers();
    clock_init();
    time_init();
    board_init();
    console_init();
    __enable_irq();
    if (!fault_safe_mode()) imus_init();

    bool was_connected = false;
    uint32_t last_ms = millis();
    uint32_t last_print = last_ms, last_noise = last_ms, last_led = last_ms;

    while (1) {
        console_task();

        bool conn = console_connected();
        if (conn && !was_connected) {
            delay_ms(50);              // let the terminal settle
            print_status();
        }
        was_connected = conn;

        int c = console_getc();
        if (c >= 0) handle_key(c);

        uint32_t now = millis();
        if (now == last_ms) continue;
        last_ms = now;
        static bool healthy;
        if (!healthy && now > 5000) { healthy = true; fault_mark_healthy(); }

        // 1 kHz: read both IMUs
        for (int i = 0; i < NUM_IMUS; i++) {
            if (!imus[i].ok) continue;
            icm_sample_t s;
            if (icm_read(&imus[i], &s)) {
                accumulate(&win[i], &s);
                accumulate(&noise[i], &s);
            } else {
                win[i].read_errors++;
                noise[i].read_errors++;
            }
        }

        if ((mode == MODE_BODY || mode == MODE_RAW) && now - last_print >= 100) {
            last_print = now;
            print_stream();
        }
        if (mode == MODE_NOISE && now - last_noise >= 1000) {
            last_noise = now;
            print_noise();
        }

        // LEDs: green = all IMUs OK; blue = heartbeat (fast blink if an IMU failed)
        bool all_ok = imus[0].ok && imus[1].ok;
        gpio_write(LED_GREEN_PORT, LED_GREEN_PIN, all_ok);
        if (now - last_led >= (all_ok ? 500u : 100u)) {
            last_led = now;
            gpio_toggle(LED_BLUE_PORT, LED_BLUE_PIN);
        }
    }
}
