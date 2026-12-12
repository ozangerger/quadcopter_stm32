#include "ibus.h"
#include "gpio.h"
#include "time.h"
#include "stm32h7xx.h"
#include <string.h>

#define IBUS_FRAME_LEN 32
#define IBUS_BAUD      115200u
#define USART_KER_HZ   100000000u   // USART6 kernel clock = APB2 (reset default)

static uint8_t buf[IBUS_FRAME_LEN];
static unsigned idx;
static volatile ibus_state_t state;

static void frame_done(void)
{
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 30; i++) sum -= buf[i];
    uint16_t rx = (uint16_t)(buf[30] | (buf[31] << 8));
    if (sum != rx) { state.checksum_errors++; return; }

    for (int c = 0; c < IBUS_CHANNELS; c++)
        state.ch[c] = (uint16_t)((buf[2 + 2 * c] | (buf[3 + 2 * c] << 8)) & 0x0FFF);
    state.last_frame_ms = millis();
    state.frames++;
}

void USART6_IRQHandler(void)
{
    uint32_t isr = USART6->ISR;

    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        USART6->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        state.uart_errors++;
        idx = 0;
    }
    if (isr & USART_ISR_RXNE_RXFNE) {
        uint8_t b = (uint8_t)USART6->RDR;
        // Resync on the header: 0x20 (length) then 0x40 (command).
        if ((idx == 0 && b != 0x20) || (idx == 1 && b != 0x40)) {
            idx = 0;
        } else {
            buf[idx++] = b;
            if (idx == IBUS_FRAME_LEN) { frame_done(); idx = 0; }
        }
    }
    if (isr & USART_ISR_IDLE) {          // line went quiet: next byte starts a frame
        USART6->ICR = USART_ICR_IDLECF;
        idx = 0;
    }
}

void ibus_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_USART6EN;
    (void)RCC->APB2ENR;

    // PC7 = USART6_RX (AF7), pull-up keeps an unplugged line at idle level.
    gpio_config(GPIOC, 7, GPIO_AF, 7, GPIO_SPEED_LOW);
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3u << 14)) | (1u << 14);

    USART6->CR1 = 0;
    USART6->BRR = (USART_KER_HZ + IBUS_BAUD / 2) / IBUS_BAUD;
    USART6->CR2 = 0;                     // 1 stop bit, no inversion
    USART6->CR3 = 0;
    USART6->CR1 = USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_IDLEIE | USART_CR1_UE;

    NVIC_SetPriority(USART6_IRQn, 6);
    NVIC_EnableIRQ(USART6_IRQn);
}

void ibus_get(ibus_state_t *out)
{
    __disable_irq();
    memcpy(out, (const void *)&state, sizeof(*out));
    __enable_irq();
}

bool ibus_link_ok(const ibus_state_t *s, uint32_t now_ms)
{
    if (s->frames == 0) return false;
    // Signed: a frame can arrive after the caller read the clock.
    if ((int32_t)(now_ms - s->last_frame_ms) > (int32_t)IBUS_TIMEOUT_MS) return false;
    return s->ch[2] >= IBUS_FAILSAFE_THR_US;
}
