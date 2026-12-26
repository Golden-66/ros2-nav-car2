/* 168MHz: AHB=168 APB1=42(定时器84) APB2=84(定时器168)
 * 烧录前务必核对板载晶振丝印: 代码按 8MHz HSE 编写; 若实物为 25MHz 必须先改 M 分频 */
#include "stm32f4xx.h"
#include "bsp.h"

int Clock_Init(void) {
    int hse_failed = 0;

    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;                               /* RCC 使能读回屏障 */
    PWR->CR |= PWR_CR_VOS;

    RCC->CR |= RCC_CR_HSEON;                          /* 待实板确认: 8MHz 外部晶振 */
    for (uint32_t i = 0; !(RCC->CR & RCC_CR_HSERDY); i++) {
        if (i > 200000u) {
            hse_failed = 1;
            RCC->CR &= ~RCC_CR_HSEON;                 /* 起振失败时关闭 HSE */
            break;
        }
    }

    uint32_t m = hse_failed ? 16u : 8u;               /* VCO 输入 1MHz */
    RCC->PLLCFGR = m | (336u << 6) | (0u << 16) | (7u << 24) |
                   (hse_failed ? 0u : RCC_PLLCFGR_PLLSRC_HSE);
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {}

    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_5WS) {}

    RCC->CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}

    SystemCoreClock = 168000000u;
    return hse_failed;
}
