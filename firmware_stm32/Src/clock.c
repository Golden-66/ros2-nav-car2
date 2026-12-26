/* 168MHz: AHB=168 APB1=42(定时器84) APB2=84(定时器168) */
#include "stm32f4xx.h"
#include "bsp.h"

int Clock_Init(void) {
    int hse_failed = 0;
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR |= PWR_CR_VOS;
    RCC->CR |= RCC_CR_HSEON;                          /* 板载 8MHz 晶振 */
    for (uint32_t i = 0; !(RCC->CR & RCC_CR_HSERDY); i++)
        if (i > 200000u) { hse_failed = 1; break; }

    uint32_t m = hse_failed ? 16 : 8;                 /* VCO 输入 1MHz */
    RCC->PLLCFGR = m | (336u << 6) | (0u << 16) | (7u << 24) |
                   (hse_failed ? 0u : RCC_PLLCFGR_PLLSRC_HSE);
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {}

    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    RCC->CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
    SystemCoreClock = 168000000u;
    return hse_failed;
}
