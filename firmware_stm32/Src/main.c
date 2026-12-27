/* 裸机基线入口 (make 默认目标, 方案 A: bxCAN1 1Mbps + 成品 CAN 伺服):
 * 中断: TIM6 控制环(优先级 1) > CAN1 RX/SCE(优先级 2) > USART1/DMA(优先级 3)。
 * 内置 DWT->CYCCNT 周期最大偏差与最大执行时间统计, 用于阶段 3 与全静态 FreeRTOS 对比。 */
#include "stm32f4xx.h"
#include "bsp.h"
#include "app.h"
#include "config.h"

static volatile uint32_t ticks;
static volatile uint32_t dwt_samples;
static volatile uint32_t dwt_max_err_us;
static volatile uint32_t dwt_max_wcet_us;
static volatile uint8_t  dwt_have_prev;
static volatile uint32_t dwt_prev_cyc;
static volatile uint8_t  hang_ctrl_req;

void App_Lock(void)   { __disable_irq(); }
void App_Unlock(void) { __enable_irq(); }

static void dwt_metrics_reset(void) {
    __disable_irq();
    dwt_samples = 0u;
    dwt_max_err_us = 0u;
    dwt_max_wcet_us = 0u;
    dwt_have_prev = 0u;
    __enable_irq();
}

static void control_timer_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    (void)RCC->APB1ENR;
    TIM6->PSC = 8400u - 1u;                  /* APB1 定时器 84MHz -> 10kHz */
    TIM6->ARR = CONTROL_DT_MS * 10u - 1u;    /* 10ms */
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0u;
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM6_DAC_IRQn, 1u);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}

void TIM6_DAC_IRQHandler(void) {
    uint32_t t0 = Dwt_Cycles();
    TIM6->SR = 0u;
    (void)TIM6->SR;

    if (hang_ctrl_req) {
        for (;;) {}                          /* 验证控制中断卡死时 IWDG 复位 */
    }

    if (dwt_have_prev) {
        uint32_t period_us = Dwt_CyclesToUs(t0 - dwt_prev_cyc);
        uint32_t target_us = CONTROL_DT_MS * 1000u;
        uint32_t err_us = period_us > target_us ? (period_us - target_us) : (target_us - period_us);
        if (err_us > dwt_max_err_us) dwt_max_err_us = err_us;
    }
    dwt_prev_cyc = t0;
    dwt_have_prev = 1u;

    /* 取空 bxCAN 接收环形队列中的伺服反馈帧并执行控制步进 */
    Can_Frame_t cf;
    while (Can_Read(&cf)) {
        App_CanRx(cf.std_id, cf.data, cf.dlc);
    }

    Can_PollRecovery(CONTROL_DT_MS);
    App_CanCmd_t c = App_Control(Can_IsBusOff());
    (void)Can_Send(c.std_id, c.data, c.dlc);

    uint32_t wcet_us = Dwt_CyclesToUs(Dwt_Cycles() - t0);
    if (wcet_us > dwt_max_wcet_us) dwt_max_wcet_us = wcet_us;
    dwt_samples++;
    ticks++;
}

/* STM32F407 LSI 17~47kHz; PR=3(/32), RLR=400 -> 32kHz 约 400ms, 47kHz 约 272ms
 * 调试安全: 打断点前必须断开电机动力电源, 不可仅依赖软件保护 */
static void watchdog_start(void) {
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = 3u;
    IWDG->RLR = 400u;
    while (IWDG->SR) {}
    IWDG->KR = 0xAAAAu;
}

int main(void) {
    NVIC_SetPriorityGrouping(3u);

    uint16_t boot = 0u;
    if (RCC->CSR & RCC_CSR_IWDGRSTF) boot |= PROTO_ST_IWDG_RESET;
    RCC->CSR |= RCC_CSR_RMVF;
    if (Clock_Init()) boot |= PROTO_ST_HSE_FAILED;

    Dwt_Init();
    App_Init(boot);
    (void)Can_Init(2u);
    Uart_Init(3u);
    control_timer_init();
    watchdog_start();

    uint32_t fed = 0u, sent_odom = 0u, sent_metrics = 0u;
    uint8_t rx[64], tx[3 * PROTO_MAX_FRAME];

    for (;;) {
        size_t n;
        while ((n = Uart_Read(rx, sizeof rx)) > 0u) App_Rx(rx, n);

        if (App_TakeMetricsReset()) dwt_metrics_reset();

        uint8_t hang = App_TakeHangInject();
        if (hang == 1u) {
            hang_ctrl_req = 1u;
        } else if (hang == 2u || hang == 3u) {
            for (;;) {}
        }

        uint32_t now = ticks;
        if (now - sent_odom >= 2u) {         /* 50Hz ODOM + DEBUG */
            sent_odom = now;
            Proto_Metrics_t mt = {0};
            __disable_irq();
            mt.samples = dwt_samples;
            mt.period_max_err_us = dwt_max_err_us;
            mt.wcet_us = dwt_max_wcet_us;
            __enable_irq();
            mt.uart_errors = Uart_ErrorCount();
            mt.can_errors = Can_ErrorCount();
            mt.can_bus_off_cnt = Can_BusOffCount();
            if (Can_IsBusOff()) mt.flags |= PROTO_METRIC_CAN_BUSOFF;
            App_SetRuntimeMetrics(&mt);

            size_t len = App_Telemetry(tx);
            if (now - sent_metrics >= 50u) { /* 2Hz 附带 DWT/CAN 统计帧 */
                sent_metrics = now;
                len += App_TelemetryMetrics(tx + len);
            }
            (void)Uart_Send(tx, len);
        }

        if (now != fed) {
            fed = now;
            IWDG->KR = 0xAAAAu;
        }
        __WFI();
    }
}
