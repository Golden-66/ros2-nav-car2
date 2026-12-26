#ifndef BSP_H
#define BSP_H
#include <stdint.h>
#include <stddef.h>

/* 返回 0: HSE 正常; 返回 1: HSE 起振失败, 已退回 HSI+PLL。两者均为 168MHz */
int      Clock_Init(void);

/* Cortex-M4 DWT 周期计数器 (用于裸机与 FreeRTOS 时序抖动/WCET 对比) */
void     Dwt_Init(void);
uint32_t Dwt_Cycles(void);
uint32_t Dwt_CyclesToUs(uint32_t cycles);

/* USART1 DMA 串口 (irq_prio 由调用方传入, 兼容裸机与 FreeRTOS BASEPRI 边界) */
void     Uart_Init(uint32_t irq_prio);
void     Uart_SetRxNotify(void (*cb)(void));
size_t   Uart_Read(uint8_t *out, size_t max);       /* 从 DMA 环形缓冲取数据 */
int      Uart_Send(const uint8_t *data, size_t n);  /* DMA 发送; 忙或超长返回 0 */
uint16_t Uart_ErrorCount(void);                     /* ORE/FE/NE/PE 错误计数 */

/* TB6612 电机驱动: brake=短路刹车, disable=拉低 STBY(PC0) 硬件断电 */
void     Motor_Init(void);
void     Motor_Apply(int16_t left, int16_t right, int brake, int disable);

/* TIM2/TIM3 正交编码器 */
void     Encoder_Init(void);
void     Encoder_Read(int16_t *left, int16_t *right); /* 自上次调用的增量 */

#endif
