// FlySky iBUS receiver input on USART6 RX (PC7, "RX6" pad).
// 115200 8N1, not inverted. 32-byte frames every ~7 ms:
//   0x20 0x40 | 14 x uint16 LE channels (1000..2000) | uint16 LE checksum
// checksum = 0xFFFF - sum(bytes 0..29)
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define IBUS_CHANNELS 14

typedef struct {
    uint16_t ch[IBUS_CHANNELS];   // microseconds, 1000..2000 typ.
    uint32_t last_frame_ms;       // millis() of the last good frame
    uint32_t frames;              // good frames since start
    uint32_t checksum_errors;
    uint32_t uart_errors;         // overrun / framing / noise
} ibus_state_t;

void ibus_init(void);

// Link-loss rule (see docs/hardware.md): no valid frame for 100 ms, or throttle
// below 950 us (the transmitter's failsafe value, under the normal ~1000 minimum).
#define IBUS_TIMEOUT_MS        100u
#define IBUS_FAILSAFE_THR_US   950u
bool ibus_link_ok(const ibus_state_t *s, uint32_t now_ms);
// Copy of the latest state (safe to call from the main loop).
void ibus_get(ibus_state_t *out);
