#include "fault.h"
#include "stm32h7xx.h"

#define FAULT_MAGIC 0xFA017ED0u

static fault_record_t rec __attribute__((section(".noinit")));
static uint32_t reset_flags;
static bool last_was_crash;

void fault_handler_c(uint32_t *frame)
{
    if (rec.magic != FAULT_MAGIC && rec.magic != FAULT_MAGIC + 1) rec.crashes = 0;
    rec.crashes++;
    rec.cfsr  = SCB->CFSR;
    rec.hfsr  = SCB->HFSR;
    rec.mmfar = SCB->MMFAR;
    rec.bfar  = SCB->BFAR;
    rec.lr    = frame[5];
    rec.pc    = frame[6];
    rec.psr   = frame[7];
    rec.magic = FAULT_MAGIC + 1;   // "record holds a fresh crash"
    __DSB();
    NVIC_SystemReset();
}

// Pick the stack the fault frame was pushed on, pass it to the C handler.
__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile(
        "tst lr, #4      \n"
        "ite eq          \n"
        "mrseq r0, msp   \n"
        "mrsne r0, psp   \n"
        "b fault_handler_c \n");
}
void MemManage_Handler(void)  __attribute__((alias("HardFault_Handler")));
void BusFault_Handler(void)   __attribute__((alias("HardFault_Handler")));
void UsageFault_Handler(void) __attribute__((alias("HardFault_Handler")));

void fault_boot_check(void)
{
    reset_flags = RCC->RSR;
    RCC->RSR |= RCC_RSR_RMVF;

    if (rec.magic == FAULT_MAGIC + 1) {
        last_was_crash = true;
        rec.magic = FAULT_MAGIC;          // reported once
    } else if (rec.magic != FAULT_MAGIC) {
        rec.magic = FAULT_MAGIC;          // power-on: RAM content is random
        rec.crashes = 0;
    } else {
        rec.crashes = 0;                  // clean reset
    }
}

uint32_t fault_reset_flags(void)        { return reset_flags; }
const fault_record_t *fault_last(void)  { return last_was_crash ? &rec : 0; }
bool fault_safe_mode(void)              { return last_was_crash && rec.crashes >= 3; }
void fault_mark_healthy(void)           { rec.crashes = 0; }
