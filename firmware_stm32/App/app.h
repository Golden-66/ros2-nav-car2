/* 控制与通信逻辑, 不访问任何寄存器, 可在 PC 上编译运行 */
#ifndef APP_H
#define APP_H
#include <stdint.h>
#include <stddef.h>
#include "protocol.h"

typedef struct {
    int16_t left;
    int16_t right;
    uint8_t brake;    /* 1 = IN1=IN2=1 短路刹车 (正常零速停稳) */
    uint8_t disable;  /* 1 = 拉低 TB6612 STBY 切断动力 (堵转故障锁存) */
} App_Motor_t;

/* 平台提供: 保护与控制任务/中断共享的数据 (PC 上为空实现) */
void App_Lock(void);
void App_Unlock(void);

void App_Init(uint16_t boot_status);
/* 通信上下文调用: 喂入串口字节 */
void App_Rx(const uint8_t *data, size_t n);
/* 每 10ms 调用一次; 参数是本周期编码器增量(已修正方向) */
App_Motor_t App_Control(int16_t left_counts, int16_t right_counts);
/* 通信上下文调用: 生成 ODOM + DEBUG 两帧, out 至少 2*PROTO_MAX_FRAME 字节 */
size_t App_Telemetry(uint8_t *out);
/* 通信上下文调用 (2Hz): 生成 METRICS 诊断帧, out 至少 PROTO_MAX_FRAME 字节 */
size_t App_TelemetryMetrics(uint8_t *out);
/* 更新运行时 DWT / 串口错误 / RTOS 栈水位统计 */
void App_SetRuntimeMetrics(const Proto_Metrics_t *m);
/* 取走并清零一次上位机请求的 DWT 统计重置标志 */
int App_TakeMetricsReset(void);
/* 取走并清零一次上位机请求的卡死注入目标任务编号 (0=无, 1=Control, 2=Comm, 3=Monitor) */
uint8_t App_TakeHangInject(void);
#endif
