#include "vbat.h"
#include "board.h"
#include "gpio.h"
#include "time.h"

#define VBAT_CHANNEL 10u
#define ADC_VREF     3.3f
#define ADC_FULL     65535.0f
#define SPIN_LIMIT   1000000u       // bounded waits: a dead ADC must not hang boot

static bool ok;

static bool wait_for(volatile uint32_t *reg, uint32_t mask, uint32_t want)
{
    for (uint32_t n = 0; n < SPIN_LIMIT; n++)
        if ((*reg & mask) == want) return true;
    return false;
}

void vbat_init(void)
{
    ok = false;
    gpio_config(GPIOC, 0, GPIO_ANALOG, 0, GPIO_SPEED_LOW);

    // Kernel clock: per_ck (HSI, 64 MHz) / 4 = 16 MHz, within limits on all
    // silicon revisions.
    RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) | RCC_D3CCIPR_ADCSEL_1;
    RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN;
    (void)RCC->AHB1ENR;
    ADC12_COMMON->CCR = (2u << ADC_CCR_PRESC_Pos);

    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |= ADC_CR_ADVREGEN;
    delay_us(20);                                   // regulator start-up
    ADC1->CR |= ADC_CR_BOOST_1;
    ADC1->CR |= ADC_CR_ADCALLIN | ADC_CR_ADCAL;     // offset + linearity, single ended
    if (!wait_for(&ADC1->CR, ADC_CR_ADCAL, 0)) return;

    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    if (!wait_for(&ADC1->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY)) return;

    ADC1->CFGR = 0;                                 // 16 bit, single, software start
    ADC1->PCSEL = 1u << VBAT_CHANNEL;
    ADC1->SMPR2 = 7u << ADC_SMPR2_SMP10_Pos;        // longest sampling: high source impedance
    ADC1->SQR1 = VBAT_CHANNEL << ADC_SQR1_SQ1_Pos;
    ADC1->CR |= ADC_CR_ADSTART;
    ok = true;
}

bool vbat_poll(float *volts)
{
    if (!ok || !(ADC1->ISR & ADC_ISR_EOC)) return false;
    *volts = (float)ADC1->DR * (ADC_VREF / ADC_FULL) * VBAT_DIVIDER;   // reading DR clears EOC
    ADC1->CR |= ADC_CR_ADSTART;
    return true;
}
