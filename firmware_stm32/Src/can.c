/* STM32F407 原生 bxCAN1 纯 CMSIS 寄存器驱动 (CAN 2.0A, 1 Mbps)
 * 时钟: APB1 = 42 MHz -> BRP=3, TS1=11tq, TS2=2tq, SJW=1tq -> 1.000 Mbps, 采样点 85.7%
 * 硬件过滤: Filter Bank 0 (16-bit ID List) 仅放行 0x201/0x202 进入 FIFO0
 * 容错: ABOM=0 禁用盲目自动恢复, 改为受控软件冷却恢复并统计 Bus-Off 次数 */
#include <string.h>
#include "stm32f4xx.h"
#include "bsp.h"
#include "config.h"
#include "can_servo.h"

#define CAN_RX_RING_SIZE 64u   /* 两路 1kHz 反馈, 每 10ms 约 20 帧 */
#define CAN_BUSOFF_COOLDOWN_MS 200u

static Can_Frame_t rx_ring[CAN_RX_RING_SIZE];
static volatile uint32_t rx_head, rx_tail;
static volatile uint16_t can_err_cnt;
static volatile uint8_t  can_bus_off_cnt;
static volatile uint8_t  can_bus_off_flag;
static uint32_t bus_off_timer_ms;

static void gpio_af9(GPIO_TypeDef *g, uint32_t pin, int pullup) {
    g->MODER   = (g->MODER & ~(3u << (pin * 2u))) | (2u << (pin * 2u));
    g->OSPEEDR = (g->OSPEEDR & ~(3u << (pin * 2u))) | (3u << (pin * 2u));
    g->OTYPER &= ~(1u << pin);
    if (pullup) {
        g->PUPDR = (g->PUPDR & ~(3u << (pin * 2u))) | (1u << (pin * 2u));
    } else {
        g->PUPDR &= ~(3u << (pin * 2u));
    }
    if (pin < 8u) {
        g->AFR[0] = (g->AFR[0] & ~(0xFu << (pin * 4u))) | (9u << (pin * 4u));
    } else {
        uint32_t sh = (pin - 8u) * 4u;
        g->AFR[1] = (g->AFR[1] & ~(0xFu << sh)) | (9u << sh);
    }
}

static int can_enter_init(void) {
    CAN1->MCR &= ~CAN_MCR_SLEEP;
    CAN1->MCR |= CAN_MCR_INRQ;
    for (uint32_t i = 0; !(CAN1->MSR & CAN_MSR_INAK); i++) {
        if (i > 200000u) return -1;
    }
    return 0;
}

static int can_leave_init(void) {
    CAN1->MCR &= ~CAN_MCR_INRQ;
    for (uint32_t i = 0; (CAN1->MSR & CAN_MSR_INAK); i++) {
        if (i > 200000u) return -1;
    }
    return 0;
}

int Can_Init(uint32_t irq_prio) {
#if CAN1_PINMAP == 0
    /* PD0=CAN1_RX, PD1=CAN1_TX (AF9, 待实板确认) */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    (void)RCC->AHB1ENR;
    gpio_af9(GPIOD, 0u, 1);
    gpio_af9(GPIOD, 1u, 0);
#elif CAN1_PINMAP == 1
    /* PB8=CAN1_RX, PB9=CAN1_TX (AF9, 待实板确认) */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    gpio_af9(GPIOB, 8u, 1);
    gpio_af9(GPIOB, 9u, 0);
#else
    /* PA11=CAN1_RX, PA12=CAN1_TX (AF9, 注意可能与 USB OTG 冲突) */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;
    gpio_af9(GPIOA, 11u, 1);
    gpio_af9(GPIOA, 12u, 0);
#endif

    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
    (void)RCC->APB1ENR;

    rx_head = rx_tail = 0u;
    can_err_cnt = 0u;
    can_bus_off_cnt = 0u;
    can_bus_off_flag = 0u;
    bus_off_timer_ms = 0u;

    if (can_enter_init() != 0) {
        can_err_cnt++;
        return -1;
    }

    /* TXFP=1 按发送请求顺序排队; ABOM=0 由软件受控恢复 Bus-Off; 调试冻结关闭防止总线挂死 */
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_TXFP;

    /* 42MHz / (3 * (1 + 11 + 2)) = 1.000 Mbps, 采样点 85.7% */
    uint32_t btr = ((3u - 1u) << 0) | ((11u - 1u) << 16) | ((2u - 1u) << 20) | ((1u - 1u) << 24);
#if CAN_LOOPBACK_TEST
    btr |= CAN_BTR_LBKM;
#endif
    CAN1->BTR = btr;

    /* 硬件验收过滤器 Bank 0: 16-bit ID List 模式, 仅放行伺服反馈帧进入 FIFO0 */
    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FA1R &= ~CAN_FA1R_FACT0;
    CAN1->FM1R |= CAN_FM1R_FBM0;
    CAN1->FS1R &= ~CAN_FS1R_FSC0;
    CAN1->FFA1R &= ~CAN_FFA1R_FFA0;
    CAN1->sFilterRegister[0].FR1 =
        ((uint32_t)(CAN_SERVO_RIGHT_STDID << 5) << 16) | (uint32_t)(CAN_SERVO_LEFT_STDID << 5);
#if CAN_LOOPBACK_TEST
    CAN1->sFilterRegister[0].FR2 =
        ((uint32_t)(CAN_SERVO_CMD_STDID << 5) << 16) | (uint32_t)(CAN_SERVO_LEFT_STDID << 5);
#else
    CAN1->sFilterRegister[0].FR2 = CAN1->sFilterRegister[0].FR1;
#endif
    CAN1->FA1R |= CAN_FA1R_FACT0;
    CAN1->FMR &= ~CAN_FMR_FINIT;

    if (can_leave_init() != 0) {
        can_err_cnt++;
        return -1;
    }

    CAN1->IER = CAN_IER_FMPIE0 | CAN_IER_ERRIE | CAN_IER_BOFIE | CAN_IER_EPVIE | CAN_IER_LECIE;
    NVIC_SetPriority(CAN1_RX0_IRQn, irq_prio);
    NVIC_SetPriority(CAN1_SCE_IRQn, irq_prio);
    NVIC_EnableIRQ(CAN1_RX0_IRQn);
    NVIC_EnableIRQ(CAN1_SCE_IRQn);
    return 0;
}

int Can_Send(uint32_t std_id, const uint8_t *data, uint8_t dlc) {
    if (!data || dlc > 8u) return 0;
    uint32_t tsr = CAN1->TSR;
    uint32_t mb;
    if (tsr & CAN_TSR_TME0)      mb = 0u;
    else if (tsr & CAN_TSR_TME1) mb = 1u;
    else if (tsr & CAN_TSR_TME2) mb = 2u;
    else {
        if (can_err_cnt < 0xFFFFu) can_err_cnt++;
        return 0;
    }

    uint32_t lo = ((uint32_t)data[0])       | ((uint32_t)data[1] << 8) |
                  ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    uint32_t hi = ((uint32_t)data[4])       | ((uint32_t)data[5] << 8) |
                  ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);

    CAN_TxMailBox_TypeDef *tx = &CAN1->sTxMailBox[mb];
    tx->TDTR = dlc & 0x0Fu;
    tx->TDLR = lo;
    tx->TDHR = hi;
    tx->TIR  = ((std_id & 0x7FFu) << 21) | CAN_TI0R_TXRQ;
    return 1;
}

void Can_EmergencyStop(void) {
    static const uint8_t zero[8] = {0};
    /* 若 3 个邮箱都忙则取消邮箱 0 旧指令, 确保零电流急停帧立刻发出 */
    if (!(CAN1->TSR & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2))) {
        CAN1->TSR = CAN_TSR_ABRQ0;
    }
    (void)Can_Send(CAN_SERVO_CMD_STDID, zero, 8u);
}

void CAN1_RX0_IRQHandler(void) {
    while ((CAN1->RF0R & CAN_RF0R_FMP0) != 0u) {
        CAN_FIFOMailBox_TypeDef *rx = &CAN1->sFIFOMailBox[0];
        uint32_t rir  = rx->RIR;
        uint32_t rdtr = rx->RDTR;
        uint32_t lo   = rx->RDLR;
        uint32_t hi   = rx->RDHR;
        CAN1->RF0R = CAN_RF0R_RFOM0; /* 释放 FIFO0 槽位 */

        if (rir & CAN_RI0R_IDE) continue; /* 仅接收标准 11-bit 帧 */

        uint32_t next = (rx_head + 1u) % CAN_RX_RING_SIZE;
        if (next != rx_tail) {
            Can_Frame_t *f = &rx_ring[rx_head];
            f->std_id  = (rir >> 21) & 0x7FFu;
            f->dlc     = (uint8_t)(rdtr & 0x0Fu);
            f->data[0] = (uint8_t)(lo & 0xFFu);
            f->data[1] = (uint8_t)((lo >> 8) & 0xFFu);
            f->data[2] = (uint8_t)((lo >> 16) & 0xFFu);
            f->data[3] = (uint8_t)((lo >> 24) & 0xFFu);
            f->data[4] = (uint8_t)(hi & 0xFFu);
            f->data[5] = (uint8_t)((hi >> 8) & 0xFFu);
            f->data[6] = (uint8_t)((hi >> 16) & 0xFFu);
            f->data[7] = (uint8_t)((hi >> 24) & 0xFFu);
            __DMB();
            rx_head = next;
        } else {
            if (can_err_cnt < 0xFFFFu) can_err_cnt++;
        }
    }
}

void CAN1_SCE_IRQHandler(void) {
    uint32_t esr = CAN1->ESR;
    if (esr & CAN_ESR_BOFF) {
        can_bus_off_flag = 1u;
    }
    if (can_err_cnt < 0xFFFFu) can_err_cnt++;
    /* 清除 LEC 与状态变化错误中断标志 */
    CAN1->ESR = CAN_ESR_LEC;
    CAN1->MSR = CAN_MSR_ERRI;
}

int Can_Read(Can_Frame_t *out) {
    if (!out || rx_tail == rx_head) return 0;
    __DMB();
    *out = rx_ring[rx_tail];
    rx_tail = (rx_tail + 1u) % CAN_RX_RING_SIZE;
    return 1;
}

void Can_PollRecovery(uint32_t dt_ms) {
    if (CAN1->ESR & CAN_ESR_BOFF) {
        can_bus_off_flag = 1u;
        bus_off_timer_ms += dt_ms;
        if (bus_off_timer_ms >= CAN_BUSOFF_COOLDOWN_MS) {
            bus_off_timer_ms = 0u;
            /* 受控脱离恢复: 进入 INRQ 再退出正常模式, 等待 128x11 隐性位 */
            if (can_enter_init() == 0 && can_leave_init() == 0) {
                if (can_bus_off_cnt < 0xFFu) can_bus_off_cnt++;
            }
        }
    } else {
        can_bus_off_flag = 0u;
        bus_off_timer_ms = 0u;
    }
}

uint8_t Can_IsBusOff(void) {
    return (uint8_t)(can_bus_off_flag || ((CAN1->ESR & CAN_ESR_BOFF) != 0u));
}

uint16_t Can_ErrorCount(void) {
    return can_err_cnt;
}

uint8_t Can_BusOffCount(void) {
    return can_bus_off_cnt;
}
