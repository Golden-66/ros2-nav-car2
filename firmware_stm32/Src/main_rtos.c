/* 全静态 FreeRTOS 入口 (make RTOS=1):
 * - 内存: 关闭动态分配, 全部任务栈静态分配, 周期采样各任务栈最低剩余量 (HighWaterMark)
 * - 调度: TIM6 中断(优先级5)读编码器并通知高优先级 ControlTask; USART1/DMA(优先级6)通知 CommTask
 * - 看门狗: MonitorTask 汇总所有关键任务心跳位图后才喂 IWDG, 支持逐任务人为卡死注入验证复位
 * - 时序: DWT->CYCCNT 记录 10ms 周期最大偏差与最大执行时间, 与裸机基线同负载对比 */
#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp.h"
#include "app.h"
#include "config.h"

#define HB_CTRL (1u << 0)
#define HB_COMM (1u << 1)
#define HB_ALL  (HB_CTRL | HB_COMM)

/* 任务栈尺寸 (words, 1 word = 4 bytes) */
#define CTRL_STACK_WORDS 384u
#define COMM_STACK_WORDS 384u
#define MON_STACK_WORDS  256u

static StaticTask_t ctrl_tcb, comm_tcb, mon_tcb, idle_tcb;
static StackType_t  ctrl_stack[CTRL_STACK_WORDS];
static StackType_t  comm_stack[COMM_STACK_WORDS];
static StackType_t  mon_stack[MON_STACK_WORDS];
static StackType_t  idle_stack[configMINIMAL_STACK_SIZE];

static TaskHandle_t ctrl_handle, comm_handle, mon_handle;

/* TIM6 ISR -> ControlTask 交接的编码器计数与起始周期戳 */
static volatile int16_t  isr_enc_l, isr_enc_r;
static volatile uint32_t isr_t0_cyc;

/* DWT 时序统计与心跳监督 */
static volatile uint32_t dwt_samples;
static volatile uint32_t dwt_max_err_us;
static volatile uint32_t dwt_max_wcet_us;
static volatile uint8_t  dwt_have_prev;
static volatile uint32_t dwt_prev_cyc;

static volatile uint32_t hb_mask;
static volatile uint16_t stack_min_ctrl, stack_min_comm, stack_min_mon;
static volatile uint8_t  hang_target;

void App_Lock(void)   { taskENTER_CRITICAL(); }
void App_Unlock(void) { taskEXIT_CRITICAL(); }

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize) {
    *ppxIdleTaskTCBBuffer   = &idle_tcb;
    *ppxIdleTaskStackBuffer = idle_stack;
    *pulIdleTaskStackSize   = configMINIMAL_STACK_SIZE;
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    (void)pcTaskName;
    Fault_SafeStop();
}

static void dwt_metrics_reset(void) {
    taskENTER_CRITICAL();
    dwt_samples = 0u;
    dwt_max_err_us = 0u;
    dwt_max_wcet_us = 0u;
    dwt_have_prev = 0u;
    taskEXIT_CRITICAL();
}

static void uart_rx_notify_from_isr(void) {
    if (!comm_handle) return;
    BaseType_t hpw = pdFALSE;
    vTaskNotifyGiveFromISR(comm_handle, &hpw);
    portYIELD_FROM_ISR(hpw);
}

static void control_timer_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    (void)RCC->APB1ENR;
    TIM6->PSC = 8400u - 1u;                  /* APB1 定时器 84MHz -> 10kHz */
    TIM6->ARR = CONTROL_DT_MS * 10u - 1u;    /* 10ms */
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0u;
    TIM6->DIER = TIM_DIER_UIE;
    /* 必须 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5) */
    NVIC_SetPriority(TIM6_DAC_IRQn, 5u);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}

void TIM6_DAC_IRQHandler(void) {
    uint32_t t0 = Dwt_Cycles();
    TIM6->SR = 0u;
    (void)TIM6->SR;

    /* 编码器读数留在中断里, 消除任务调度抖动对采样间隔的影响 */
    int16_t l, r;
    Encoder_Read(&l, &r);
    isr_enc_l = l;
    isr_enc_r = r;
    isr_t0_cyc = t0;

    if (ctrl_handle) {
        BaseType_t hpw = pdFALSE;
        vTaskNotifyGiveFromISR(ctrl_handle, &hpw);
        portYIELD_FROM_ISR(hpw);
    }
}

/* STM32F407 LSI 17~47kHz; PR=3(/32), RLR=400 -> 32kHz 约 400ms, 47kHz 约 272ms
 * 调试安全: 打断点前必须断开电机电源, 不可依赖 DBGMCU 冻结 TIM1 */
static void watchdog_start(void) {
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = 3u;
    IWDG->RLR = 400u;
    while (IWDG->SR) {}
    IWDG->KR = 0xAAAAu;
}

static void control_task(void *arg) {
    (void)arg;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (hang_target == 1u) {
            for (;;) {}                      /* 人为卡死 ControlTask 验证 IWDG 复位 */
        }

        uint32_t t_start = Dwt_Cycles();
        uint32_t t_isr = isr_t0_cyc;
        int16_t l = isr_enc_l;
        int16_t r = isr_enc_r;

        /* 统计任务实际启动时刻的 10ms 周期最大偏差 (含 ISR + RTOS 唤醒抖动) */
        if (dwt_have_prev) {
            uint32_t period_us = Dwt_CyclesToUs(t_start - dwt_prev_cyc);
            uint32_t target_us = CONTROL_DT_MS * 1000u;
            uint32_t err_us = period_us > target_us ? (period_us - target_us) : (target_us - period_us);
            if (err_us > dwt_max_err_us) dwt_max_err_us = err_us;
        }
        dwt_prev_cyc = t_start;
        dwt_have_prev = 1u;

        App_Motor_t m = App_Control(l, r);
        Motor_Apply(m.left, m.right, m.brake, m.disable);

        /* WCET 从 TIM6 边沿算到电机 PWM 写完, 涵盖唤醒+控制全链路 */
        uint32_t wcet_us = Dwt_CyclesToUs(Dwt_Cycles() - t_isr);
        if (wcet_us > dwt_max_wcet_us) dwt_max_wcet_us = wcet_us;
        dwt_samples++;

        taskENTER_CRITICAL();
        hb_mask |= HB_CTRL;
        taskEXIT_CRITICAL();
    }
}

static void comm_task(void *arg) {
    (void)arg;
    uint8_t rx[64], tx[3 * PROTO_MAX_FRAME];
    TickType_t last_odom = xTaskGetTickCount();
    TickType_t last_metrics = last_odom;

    for (;;) {
        /* 有串口中断立即唤醒; 无输入时最长 20ms 唤醒一次发 50Hz 遥测 */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));

        if (hang_target == 2u) {
            for (;;) {}                      /* 人为卡死 CommTask 验证 IWDG 复位 */
        }

        size_t n;
        while ((n = Uart_Read(rx, sizeof rx)) > 0u) App_Rx(rx, n);

        if (App_TakeMetricsReset()) dwt_metrics_reset();

        uint8_t inj = App_TakeHangInject();
        if (inj >= 1u && inj <= 3u) hang_target = inj;

        TickType_t now = xTaskGetTickCount();
        if ((now - last_odom) >= pdMS_TO_TICKS(20)) {
            last_odom = now;

            Proto_Metrics_t mt = {0};
            taskENTER_CRITICAL();
            mt.samples = dwt_samples;
            mt.period_max_err_us = dwt_max_err_us;
            mt.wcet_us = dwt_max_wcet_us;
            mt.stack_min_ctrl = stack_min_ctrl;
            mt.stack_min_comm = stack_min_comm;
            mt.stack_min_mon  = stack_min_mon;
            taskEXIT_CRITICAL();
            mt.uart_errors = Uart_ErrorCount();
            mt.flags = PROTO_METRIC_RTOS;
            App_SetRuntimeMetrics(&mt);

            size_t len = App_Telemetry(tx);
            if ((now - last_metrics) >= pdMS_TO_TICKS(500)) {
                last_metrics = now;
                len += App_TelemetryMetrics(tx + len);
            }
            (void)Uart_Send(tx, len);
        }

        taskENTER_CRITICAL();
        hb_mask |= HB_COMM;
        taskEXIT_CRITICAL();
    }
}

static void monitor_task(void *arg) {
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t miss_cnt = 0u;

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50));

        if (hang_target == 3u) {
            for (;;) {}                      /* 人为卡死 MonitorTask 验证 IWDG 复位 */
        }

        uint16_t s_ctrl = (uint16_t)uxTaskGetStackHighWaterMark(ctrl_handle);
        uint16_t s_comm = (uint16_t)uxTaskGetStackHighWaterMark(comm_handle);
        uint16_t s_mon  = (uint16_t)uxTaskGetStackHighWaterMark(mon_handle);

        uint32_t mask;
        taskENTER_CRITICAL();
        stack_min_ctrl = s_ctrl;
        stack_min_comm = s_comm;
        stack_min_mon  = s_mon;
        mask = hb_mask;
        if ((mask & HB_ALL) == HB_ALL) {
            hb_mask = 0u;
        }
        taskEXIT_CRITICAL();

        if ((mask & HB_ALL) == HB_ALL) {
            miss_cnt = 0u;
            IWDG->KR = 0xAAAAu;              /* 全部关键任务均按时报到才喂狗 */
        } else {
            miss_cnt++;
            if (miss_cnt >= 3u) {
                /* 150ms 内有关键任务未签到: 先主动拉低 STBY 断电, 停喂等待 IWDG 复位 */
                Motor_Apply(0, 0, 0, 1);
            }
        }
    }
}

int main(void) {
    NVIC_SetPriorityGrouping(3u);            /* Group 4: FreeRTOS Cortex-M4 强制要求 */

    uint16_t boot = PROTO_ST_RTOS;
    if (RCC->CSR & RCC_CSR_IWDGRSTF) boot |= PROTO_ST_IWDG_RESET;
    RCC->CSR |= RCC_CSR_RMVF;
    if (Clock_Init()) boot |= PROTO_ST_HSE_FAILED;

    Dwt_Init();
    Motor_Init();
    Encoder_Init();
    App_Init(boot);

    ctrl_handle = xTaskCreateStatic(control_task, "ctrl", CTRL_STACK_WORDS, NULL, 4,
                                    ctrl_stack, &ctrl_tcb);
    comm_handle = xTaskCreateStatic(comm_task, "comm", COMM_STACK_WORDS, NULL, 3,
                                    comm_stack, &comm_tcb);
    mon_handle  = xTaskCreateStatic(monitor_task, "mon", MON_STACK_WORDS, NULL, 2,
                                    mon_stack, &mon_tcb);

    Uart_SetRxNotify(uart_rx_notify_from_isr);
    Uart_Init(6u);                           /* 优先级 6 >= MAX_SYSCALL(5) */
    control_timer_init();                    /* 优先级 5 >= MAX_SYSCALL(5) */
    watchdog_start();

    vTaskStartScheduler();
    Fault_SafeStop();
    return 0;
}
