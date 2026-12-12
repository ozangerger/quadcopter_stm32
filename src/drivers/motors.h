// ESC outputs S1-S4: standard PWM, 1 us resolution, 400 Hz (or 50 Hz) frame.
//   S1 PB0 TIM3_CH3   S2 PB1 TIM3_CH4   S3 PA0 TIM5_CH1   S4 PA1 TIM5_CH2
// Outputs start disabled: pins driven low, no pulses, so SimonK ESCs do not arm.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define MOTOR_COUNT    4
#define MOTOR_MIN_US   1000u
#define MOTOR_MAX_US   2000u

void motors_init(void);
// Frame rate: 400 Hz (default) or 50 Hz (classic servo rate, any ESC).
void motors_set_frame_hz(uint32_t hz);
uint32_t motors_frame_hz(void);
// Enable: start pulses at MOTOR_MIN_US on all outputs. Disable: pins low, no pulses.
void motors_enable(bool on);
bool motors_enabled(void);
// Set one output (0..3 = S1..S4). Clamped to MIN..MAX. Ignored while disabled.
void motors_set_us(unsigned idx, uint16_t us);
void motors_all_min(void);
uint16_t motors_get_us(unsigned idx);

// Stall guard. The main loop calls motors_heartbeat() every millisecond and the
// SysTick interrupt calls motors_guard_tick(). After MOTOR_STALL_MS without a
// heartbeat every output drops to MOTOR_MIN_US.
#define MOTOR_STALL_MS 100u
void motors_guard_tick(void);
bool motors_heartbeat(void);   // true if the guard fired since the last call

// Self-test: sample the output pin's input register for `ms` milliseconds and
// measure what is really on the pin.
typedef struct {
    uint32_t samples, high;     // pin read high in `high` of `samples` reads
    uint32_t rising_edges;
    float    duty;              // high / samples
    float    freq_hz;           // rising edges per second
    float    pulse_us;          // duty / freq
} motor_pin_check_t;
void motors_pin_check(unsigned idx, uint32_t ms, motor_pin_check_t *r);
