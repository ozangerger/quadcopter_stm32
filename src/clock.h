#pragma once
// HSE 8 MHz -> PLL1 400 MHz CPU, 200 MHz AHB, 100 MHz APB.
// PLL1Q 100 MHz (SPI1-3 kernel clock), PLL3Q 48 MHz (USB).
void clock_init(void);
