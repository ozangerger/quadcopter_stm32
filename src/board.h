// Matek H743-SLIM V3 pin map. See docs/hardware.md.
#pragma once
#include "stm32h7xx.h"

#define SYSCLK_HZ   400000000u   // CPU
#define HCLK_HZ     200000000u   // AXI/AHB
#define PCLK_HZ     100000000u   // all APB buses

// LEDs (PE4 is red on this board; ArduPilot names it green)
#define LED_BLUE_PORT   GPIOE
#define LED_BLUE_PIN    3
#define LED_GREEN_PORT  GPIOE
#define LED_GREEN_PIN   4

// Battery sense on PC0: battery volts = pin volts x this. Nominal 11; adjust
// against a multimeter. 2026-12-12: 11.0 read 12.00 V for 11.9 V measured.
#define VBAT_DIVIDER    10.91f

// SPI1: ICM42688-P (primary IMU)
#define IMU1_SPI        SPI1
#define IMU1_CS_PORT    GPIOC
#define IMU1_CS_PIN     15

// SPI4: ICM42605 (backup IMU). PE11 is the V1 ICM20602 CS: kept high.
#define IMU2_SPI        SPI4
#define IMU2_CS_PORT    GPIOC
#define IMU2_CS_PIN     13
#define SPI4_SPARE_CS_PORT GPIOE
#define SPI4_SPARE_CS_PIN  11
