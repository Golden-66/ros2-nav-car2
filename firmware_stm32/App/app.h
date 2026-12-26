/* 控制与通信逻辑, 不访问任何寄存器, 可在 PC 上编译运行 */
#ifndef APP_H
#define APP_H
#include <stdint.h>
#include <stddef.h>
#include "protocol.h"

typedef struct { int16_t left, right; uint8_t brake; } App_Motor_t;

/* 平台提供: 保护与控制中断共享的数据 (PC 上为空实现) */
void App_Lock(void);
void App_Unlock(void);

void App_Init(uint16_t boot_status);
/* 主循环调用: 喂入串口字节 */
void App_Rx(const uint8_t *data, size_t n);
/* 每 10ms 调用一次(单片机上在定时器中断里); 参数是本周期编码器增量(已修正方向) */
App_Motor_t App_Control(int16_t left_counts, int16_t right_counts);
/* 主循环调用: 生成 ODOM + DEBUG 两帧, out 至少 2*PROTO_MAX_FRAME 字节 */
size_t App_Telemetry(uint8_t *out);
#endif
