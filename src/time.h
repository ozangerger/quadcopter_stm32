#pragma once
#include <stdint.h>

void time_init(void);           // SysTick 1 kHz + DWT cycle counter
uint32_t millis(void);
uint32_t micros(void);          // wraps after 71 min; differences stay right across it
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);
