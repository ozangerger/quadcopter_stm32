// Minimal GPIO helpers on top of CMSIS registers.
#pragma once
#include "stm32h7xx.h"
#include <stdbool.h>

enum { GPIO_IN = 0, GPIO_OUT = 1, GPIO_AF = 2, GPIO_ANALOG = 3 };
enum { GPIO_SPEED_LOW = 0, GPIO_SPEED_MED = 1, GPIO_SPEED_HIGH = 2, GPIO_SPEED_VHIGH = 3 };

static inline void gpio_config(GPIO_TypeDef *p, unsigned pin, unsigned mode, unsigned af, unsigned speed)
{
    p->MODER   = (p->MODER   & ~(3u << (pin * 2))) | (mode  << (pin * 2));
    p->OSPEEDR = (p->OSPEEDR & ~(3u << (pin * 2))) | (speed << (pin * 2));
    p->OTYPER &= ~(1u << pin);                     // push-pull
    p->PUPDR  &= ~(3u << (pin * 2));               // no pull
    volatile uint32_t *afr = &p->AFR[pin >> 3];
    unsigned sh = (pin & 7) * 4;
    *afr = (*afr & ~(0xFu << sh)) | (af << sh);
}

static inline void gpio_write(GPIO_TypeDef *p, unsigned pin, bool high)
{
    p->BSRR = high ? (1u << pin) : (1u << (pin + 16));
}

static inline void gpio_toggle(GPIO_TypeDef *p, unsigned pin)
{
    p->ODR ^= (1u << pin);
}
