// Independent hardware watchdog (IWDG1, own 32 kHz oscillator). It resets the
// board if the main loop stops completely, which also stops the motor pulses.
// Once started only a reset stops it, so it would also reset the ROM
// bootloader: a bootloader request goes through a reset first.
#pragma once
#include <stdbool.h>

#define WATCHDOG_MS 1000u

void watchdog_start(void);              // harmless if already running
bool watchdog_running(void);
void watchdog_feed(void);
void watchdog_reset_to_bootloader(void);        // does not return
bool watchdog_take_bootloader_request(void);    // true once, after that reset
