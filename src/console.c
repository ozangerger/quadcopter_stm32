#include "console.h"
#include "board.h"
#include "gpio.h"
#include "time.h"
#include "tusb.h"
#include <stdarg.h>
#include <stdio.h>

void OTG_FS_IRQHandler(void)
{
    tusb_int_handler(0, true);
}

uint32_t tusb_time_millis_api(void)
{
    return millis();
}

void console_init(void)
{
    // PA11 = D-, PA12 = D+ (USB2 OTG FS, AF10)
    gpio_config(GPIOA, 11, GPIO_AF, 10, GPIO_SPEED_VHIGH);
    gpio_config(GPIOA, 12, GPIO_AF, 10, GPIO_SPEED_VHIGH);

    PWR->CR3 |= PWR_CR3_USB33DEN;               // USB transceiver supply detector
    while (!(PWR->CR3 & PWR_CR3_USB33RDY)) {}
    RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGFSEN;
    (void)RCC->AHB1ENR;

    NVIC_SetPriority(OTG_FS_IRQn, 10);
    const tusb_rhport_init_t init = { .role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL };
    tusb_init(0, &init);
}

void console_task(void)
{
    tud_task();
}

bool console_connected(void)
{
    return tud_cdc_connected();
}

void console_printf(const char *fmt, ...)
{
    if (!tud_cdc_connected()) return;

    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;

    // Wait up to 20 ms for space, then drop the rest (slow or stalled terminal).
    int off = 0;
    uint32_t start = millis();
    while (off < n && millis() - start < 20) {
        off += tud_cdc_write(buf + off, n - off);
        if (off < n) tud_task();
    }
    tud_cdc_write_flush();
}

int console_write(const void *data, int len)
{
    if (!tud_cdc_connected()) return 0;
    int n = (int)tud_cdc_write(data, (uint32_t)len);
    tud_cdc_write_flush();
    return n;
}

int console_getc(void)
{
    return tud_cdc_available() ? tud_cdc_read_char() : -1;
}
