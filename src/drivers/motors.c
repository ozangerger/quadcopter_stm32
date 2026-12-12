#include "motors.h"
#include "gpio.h"
#include "stm32h7xx.h"
#include "time.h"

// APB1 timer clock = 2 x 100 MHz = 200 MHz.
#define TIMER_CLK_HZ  200000000u
#define TICK_HZ       1000000u          // 1 us per count
#define FRAME_HZ_DEFAULT 400u

typedef struct {
    GPIO_TypeDef *port;
    unsigned      pin;
    unsigned      af;
    volatile uint32_t *ccr;
} motor_out_t;

static const motor_out_t out[MOTOR_COUNT] = {
    { GPIOB, 0, 2, &TIM3->CCR3 },   // S1
    { GPIOB, 1, 2, &TIM3->CCR4 },   // S2
    { GPIOA, 0, 2, &TIM5->CCR1 },   // S3
    { GPIOA, 1, 2, &TIM5->CCR2 },   // S4
};

static bool enabled;
static uint32_t frame_hz = FRAME_HZ_DEFAULT;
static uint16_t value[MOTOR_COUNT];
static volatile uint32_t stale_ms;
static volatile bool     guard_fired;

static void pins_low(void)
{
    for (unsigned i = 0; i < MOTOR_COUNT; i++) {
        gpio_write(out[i].port, out[i].pin, false);
        gpio_config(out[i].port, out[i].pin, GPIO_OUT, 0, GPIO_SPEED_LOW);
    }
}

static void timer_setup(TIM_TypeDef *t)
{
    t->CR1 = 0;
    t->PSC = TIMER_CLK_HZ / TICK_HZ - 1;
    t->ARR = TICK_HZ / frame_hz - 1;      // 2500 us at 400 Hz
    t->CR1 = TIM_CR1_ARPE;
}

void motors_init(void)
{
    RCC->APB1LENR |= RCC_APB1LENR_TIM3EN | RCC_APB1LENR_TIM5EN;
    (void)RCC->APB1LENR;
    pins_low();

    timer_setup(TIM3);
    timer_setup(TIM5);
    // PWM mode 1 with preload on the four channels.
    TIM3->CCMR2 = (6u << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE
                | (6u << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
    TIM5->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE
                | (6u << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM3->CCER = TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM5->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    enabled = false;
}

void motors_enable(bool on)
{
    if (on == enabled) return;
    if (on) {
        for (unsigned i = 0; i < MOTOR_COUNT; i++) { value[i] = MOTOR_MIN_US; *out[i].ccr = MOTOR_MIN_US; }
        TIM3->EGR = TIM_EGR_UG;
        TIM5->EGR = TIM_EGR_UG;
        TIM3->CR1 |= TIM_CR1_CEN;
        TIM5->CR1 |= TIM_CR1_CEN;
        for (unsigned i = 0; i < MOTOR_COUNT; i++)
            gpio_config(out[i].port, out[i].pin, GPIO_AF, out[i].af, GPIO_SPEED_MED);
        enabled = true;
    } else {
        pins_low();
        TIM3->CR1 &= ~TIM_CR1_CEN;
        TIM5->CR1 &= ~TIM_CR1_CEN;
        for (unsigned i = 0; i < MOTOR_COUNT; i++) { value[i] = 0; *out[i].ccr = 0; }
        enabled = false;
    }
}

bool motors_enabled(void) { return enabled; }

void motors_set_frame_hz(uint32_t hz)
{
    if (hz != 50 && hz != 400) return;
    frame_hz = hz;
    TIM3->ARR = TICK_HZ / hz - 1;          // preloaded: applies from the next frame
    TIM5->ARR = TICK_HZ / hz - 1;
}

uint32_t motors_frame_hz(void) { return frame_hz; }

void motors_set_us(unsigned idx, uint16_t us)
{
    if (!enabled || idx >= MOTOR_COUNT) return;
    if (us < MOTOR_MIN_US) us = MOTOR_MIN_US;
    if (us > MOTOR_MAX_US) us = MOTOR_MAX_US;
    value[idx] = us;
    *out[idx].ccr = us;
}

void motors_all_min(void)
{
    for (unsigned i = 0; i < MOTOR_COUNT; i++) motors_set_us(i, MOTOR_MIN_US);
}

uint16_t motors_get_us(unsigned idx) { return idx < MOTOR_COUNT ? value[idx] : 0; }

void motors_guard_tick(void)
{
    if (!enabled || stale_ms > MOTOR_STALL_MS) return;
    if (++stale_ms <= MOTOR_STALL_MS) return;
    for (unsigned i = 0; i < MOTOR_COUNT; i++) *out[i].ccr = MOTOR_MIN_US;
    guard_fired = true;
}

bool motors_heartbeat(void)
{
    stale_ms = 0;
    bool fired = guard_fired;
    guard_fired = false;
    return fired;
}

void motors_pin_check(unsigned idx, uint32_t ms, motor_pin_check_t *r)
{
    r->samples = r->high = r->rising_edges = 0;
    if (idx >= MOTOR_COUNT) return;
    GPIO_TypeDef *p = out[idx].port;
    uint32_t mask = 1u << out[idx].pin;
    uint32_t start = micros();
    bool last = p->IDR & mask;
    while (micros() - start < ms * 1000u) {
        bool v = p->IDR & mask;
        r->samples++;
        if (v) r->high++;
        if (v && !last) r->rising_edges++;
        last = v;
    }
    r->duty = r->samples ? (float)r->high / r->samples : 0;
    r->freq_hz = r->rising_edges * 1000.0f / ms;
    r->pulse_us = r->freq_hz > 0 ? r->duty / r->freq_hz * 1e6f : 0;
}
