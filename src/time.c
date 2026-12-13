#include "time.h"
#include "board.h"
#include "drivers/motors.h"

static volatile uint32_t ms_ticks;
// Microseconds up to cycle count cyc_base. CYCCNT alone wraps every 10.7 s, which would
// break differences of micros() taken across the wrap.
static uint32_t us_base, cyc_base;

#define CYC_PER_US (SYSCLK_HZ / 1000000)

void SysTick_Handler(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint32_t us = (DWT->CYCCNT - cyc_base) / CYC_PER_US;
    us_base += us;
    cyc_base += us * CYC_PER_US;
    __set_PRIMASK(pm);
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
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint32_t us = us_base + (DWT->CYCCNT - cyc_base) / CYC_PER_US;
    __set_PRIMASK(pm);
    return us;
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
