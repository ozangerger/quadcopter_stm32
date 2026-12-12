#include "clock.h"
#include "board.h"

static void wait_set(volatile uint32_t *reg, uint32_t mask)
{
    while ((*reg & mask) == 0) {}
}

void clock_init(void)
{
    // Start from a known state: the ROM bootloader may jump here (dfu-util
    // ":leave") with its own clock setup still running. Run from HSI and stop
    // the PLLs so they can be reconfigured.
    RCC->CR |= RCC_CR_HSION;
    wait_set(&RCC->CR, RCC_CR_HSIRDY);
    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != 0) {}
    RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON);
    while (RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY | RCC_CR_PLL3RDY)) {}

    // Supply from the internal LDO (no SMPS on H743); lock the choice.
    PWR->CR3 = (PWR->CR3 & ~(PWR_CR3_SCUEN | PWR_CR3_LDOEN | PWR_CR3_BYPASS)) | PWR_CR3_LDOEN;
    wait_set(&PWR->CSR1, PWR_CSR1_ACTVOSRDY);

    // Voltage scale 1 (allows 400 MHz CPU / 200 MHz AXI).
    PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS) | PWR_D3CR_VOS_1 | PWR_D3CR_VOS_0;
    wait_set(&PWR->D3CR, PWR_D3CR_VOSRDY);

    // 8 MHz crystal.
    RCC->CR |= RCC_CR_HSEON;
    wait_set(&RCC->CR, RCC_CR_HSERDY);

    // PLL source HSE, pre-dividers /4 -> 2 MHz into PLL1 and PLL3.
    RCC->PLLCKSELR = RCC_PLLCKSELR_PLLSRC_HSE
                   | (4u << RCC_PLLCKSELR_DIVM1_Pos)
                   | (0u << RCC_PLLCKSELR_DIVM2_Pos)          // PLL2 unused
                   | (4u << RCC_PLLCKSELR_DIVM3_Pos);

    // PLL1: 2 MHz * 400 = 800 MHz VCO; P /2 = 400, Q /8 = 100, R /2 = 400.
    RCC->PLL1DIVR = ((400u - 1) << RCC_PLL1DIVR_N1_Pos)
                  | ((2u - 1)   << RCC_PLL1DIVR_P1_Pos)
                  | ((8u - 1)   << RCC_PLL1DIVR_Q1_Pos)
                  | ((2u - 1)   << RCC_PLL1DIVR_R1_Pos);

    // PLL3: 2 MHz * 240 = 480 MHz VCO; Q /10 = 48 MHz for USB.
    RCC->PLL3DIVR = ((240u - 1) << RCC_PLL3DIVR_N3_Pos)
                  | ((10u - 1)  << RCC_PLL3DIVR_P3_Pos)
                  | ((10u - 1)  << RCC_PLL3DIVR_Q3_Pos)
                  | ((10u - 1)  << RCC_PLL3DIVR_R3_Pos);

    // Input range 2-4 MHz, wide VCO, integer mode, enable used outputs.
    RCC->PLLCFGR = (1u << RCC_PLLCFGR_PLL1RGE_Pos)
                 | (1u << RCC_PLLCFGR_PLL3RGE_Pos)
                 | RCC_PLLCFGR_DIVP1EN | RCC_PLLCFGR_DIVQ1EN | RCC_PLLCFGR_DIVR1EN
                 | RCC_PLLCFGR_DIVQ3EN;

    RCC->CR |= RCC_CR_PLL1ON | RCC_CR_PLL3ON;
    wait_set(&RCC->CR, RCC_CR_PLL1RDY);
    wait_set(&RCC->CR, RCC_CR_PLL3RDY);

    // Flash: 2 wait states, programming delay 2 for 200 MHz AXI at VOS1.
    FLASH->ACR = FLASH_ACR_LATENCY_2WS | (2u << FLASH_ACR_WRHIGHFREQ_Pos);
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_2WS) {}

    // Bus prescalers: CPU /1, AHB /2, all APB /2.
    RCC->D1CFGR = RCC_D1CFGR_D1CPRE_DIV1 | RCC_D1CFGR_HPRE_DIV2 | RCC_D1CFGR_D1PPRE_DIV2;
    RCC->D2CFGR = RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
    RCC->D3CFGR = RCC_D3CFGR_D3PPRE_DIV2;

    // Switch system clock to PLL1.
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL1;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL1) {}

    // USB kernel clock from PLL3Q (48 MHz, crystal accurate).
    RCC->D2CCIP2R = (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USBSEL) | RCC_D2CCIP2R_USBSEL_1;

    SystemCoreClock = SYSCLK_HZ;

    // Instruction cache on. Data cache stays off until DMA buffers are sorted out.
    SCB_EnableICache();
}
