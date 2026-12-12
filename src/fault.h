// Crash capture: CPU faults are recorded in RAM that survives a reset, then
// the chip resets. The next boot reports what happened.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t magic;
    uint32_t crashes;        // consecutive crash resets (cleared after a good run)
    uint32_t cfsr, hfsr, mmfar, bfar;
    uint32_t pc, lr, psr;
} fault_record_t;

// Call first in main(). Reads and clears the reset-cause flags.
void fault_boot_check(void);
uint32_t fault_reset_flags(void);             // RCC->RSR as found at boot
const fault_record_t *fault_last(void);       // NULL if the last reset was not a crash
bool fault_safe_mode(void);                   // true after 3 crash resets in a row
void fault_mark_healthy(void);                // call once the firmware has run fine for a while
