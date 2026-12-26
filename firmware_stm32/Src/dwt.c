/* Cortex-M4 DWT->CYCCNT 高精度周期计数 (168MHz 下分辨率 5.95ns) */
#include "stm32f4xx.h"
#include "bsp.h"

void Dwt_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t Dwt_Cycles(void) {
    return DWT->CYCCNT;
}

uint32_t Dwt_CyclesToUs(uint32_t cycles) {
    uint32_t mhz = SystemCoreClock / 1000000u;
    if (mhz == 0u) mhz = 168u;
    return cycles / mhz;
}
