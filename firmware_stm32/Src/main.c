/* 中断: TIM6 控制环(优先级1) > 串口/DMA 唤醒(3)。协议解析和发送都在主循环。 */
#include "stm32f4xx.h"
#include "bsp.h"
#include "app.h"
#include "config.h"

static volatile uint32_t ticks;

void App_Lock(void)   { __disable_irq(); }
void App_Unlock(void) { __enable_irq(); }

static void control_timer_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    TIM6->PSC = 8400 - 1;                      /* 84MHz -> 10kHz */
    TIM6->ARR = CONTROL_DT_MS * 10 - 1;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0;
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM6_DAC_IRQn, 1);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}

void TIM6_DAC_IRQHandler(void) {
    TIM6->SR = 0;
    int16_t l, r;
    Encoder_Read(&l, &r);
    App_Motor_t m = App_Control(l, r);
    Motor_Apply(m.left, m.right, m.brake);
    ticks++;
}

/* LSI 约 32kHz(偏差大), /32 后重装 100 约 100ms; 调试暂停时冻结 */
static void watchdog_start(void) {
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    IWDG->KR = 0xCCCC;
    IWDG->KR = 0x5555;
    IWDG->PR = 3;
    IWDG->RLR = 100;
    while (IWDG->SR) {}
    IWDG->KR = 0xAAAA;
}

int main(void) {
    uint16_t boot = 0;
    if (RCC->CSR & RCC_CSR_IWDGRSTF) boot |= PROTO_ST_IWDG_RESET;
    RCC->CSR |= RCC_CSR_RMVF;
    if (Clock_Init()) boot |= PROTO_ST_HSE_FAILED;

    Motor_Init();
    Encoder_Init();
    App_Init(boot);
    Uart_Init();
    control_timer_init();
    watchdog_start();

    uint32_t fed = 0, sent = 0;
    uint8_t rx[64], tx[2 * PROTO_MAX_FRAME];
    for (;;) {
        size_t n;
        while ((n = Uart_Read(rx, sizeof rx)) > 0) App_Rx(rx, n);

        uint32_t now = ticks;
        if (now - sent >= 2) {                 /* 50Hz */
            sent = now;
            size_t len = App_Telemetry(tx);
            (void)Uart_Send(tx, len);          /* 忙则丢弃本帧, 上位机按序号可见 */
        }
        /* 控制中断和主循环都在运行时才喂狗 */
        if (now != fed) { fed = now; IWDG->KR = 0xAAAA; }
        __WFI();
    }
}
