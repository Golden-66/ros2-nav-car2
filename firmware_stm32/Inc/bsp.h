#ifndef BSP_H
#define BSP_H
#include <stdint.h>
#include <stddef.h>
/* 返回 0: HSE 正常; 返回 1: HSE 起振失败, 已退回 HSI+PLL。两者都是 168MHz */
int  Clock_Init(void);
void Uart_Init(void);
size_t Uart_Read(uint8_t *out, size_t max);        /* 从 DMA 环形缓冲取数据 */
int  Uart_Send(const uint8_t *data, size_t n);     /* DMA 发送; 上一帧未发完返回 0 */
void Motor_Init(void);
void Motor_Apply(int16_t left, int16_t right, int brake);
void Encoder_Init(void);
void Encoder_Read(int16_t *left, int16_t *right);  /* 自上次调用的增量 */
#endif
