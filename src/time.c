#include "time.h"
#include "board.h"
#include "drivers/motors.h"

static volatile uint32_t ms_ticks;

void SysTick_Handler(void)
{
    ms_ticks++;
    motors_guard_tick();
}

void time_init(void)
{
    SysTick_Config(SYSCLK_HZ / 1000);
    NVIC_SetPriority(SysTick_IRQn, 2);   // above USB and iBUS: the motor stall guard runs here

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55;            // unlock DWT on Cortex-M7
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t millis(void)
{
    return ms_ticks;
}

uint32_t micros(void)
{
    return DWT->CYCCNT / (SYSCLK_HZ / 1000000);
}

void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SYSCLK_HZ / 1000000);
    while (DWT->CYCCNT - start < cycles) {}
}

void delay_ms(uint32_t ms)
{
    while (ms--) delay_us(1000);
}
