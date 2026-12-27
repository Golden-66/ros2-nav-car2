#ifndef BSP_H
#define BSP_H
#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint32_t std_id;
    uint8_t  dlc;
    uint8_t  data[8];
} Can_Frame_t;

/* 返回 0: HSE 正常; 返回 1: HSE 起振失败, 已退回 HSI+PLL。两者均为 168MHz */
int      Clock_Init(void);

/* Cortex-M4 DWT 周期计数器 (用于裸机与 FreeRTOS 时序抖动/WCET 对比) */
void     Dwt_Init(void);
uint32_t Dwt_Cycles(void);
uint32_t Dwt_CyclesToUs(uint32_t cycles);

/* USART1 DMA 串口 (115200 8N1) */
void     Uart_Init(uint32_t irq_prio);
void     Uart_SetRxNotify(void (*cb)(void));
size_t   Uart_Read(uint8_t *out, size_t max);
int      Uart_Send(const uint8_t *data, size_t n);
uint16_t Uart_ErrorCount(void);

/* STM32F407 原生 bxCAN1 (1Mbps, 硬件过滤器仅放行伺服帧, 受控 Bus-Off 恢复) */
int      Can_Init(uint32_t irq_prio);
int      Can_Send(uint32_t std_id, const uint8_t *data, uint8_t dlc);
int      Can_Read(Can_Frame_t *out);
void     Can_EmergencyStop(void);           /* 立即下发 0x200 全零电流帧切断力矩 */
void     Can_PollRecovery(uint32_t dt_ms);  /* 受控 Bus-Off 脱离恢复状态机 */
uint8_t  Can_IsBusOff(void);
uint16_t Can_ErrorCount(void);
uint8_t  Can_BusOffCount(void);

#endif
