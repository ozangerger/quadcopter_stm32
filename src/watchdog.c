#include "watchdog.h"
#include "stm32h7xx.h"
#include <stdint.h>

#define BOOT_MAGIC 0xB007DF00u

static uint32_t boot_request __attribute__((section(".noinit")));
static bool running;

void watchdog_start(void)
{
    if (running) return;
    IWDG1->KR = 0xCCCC;                 // start (also starts the LSI)
    IWDG1->KR = 0x5555;                 // allow writes to PR and RLR
    IWDG1->PR = 3;                      // LSI / 32: about 1 ms per count
    IWDG1->RLR = WATCHDOG_MS - 1;
    for (uint32_t n = 0; IWDG1->SR && n < 1000000u; n++) {}
    IWDG1->KR = 0xAAAA;                 // load the new reload value
    running = true;
}

bool watchdog_running(void) { return running; }

void watchdog_feed(void)
{
    if (running) IWDG1->KR = 0xAAAA;
}

void watchdog_reset_to_bootloader(void)
{
    boot_request = BOOT_MAGIC;
    __DSB();
    NVIC_SystemReset();
}

bool watchdog_take_bootloader_request(void)
{
    bool asked = boot_request == BOOT_MAGIC;
    boot_request = 0;
    return asked;
}
