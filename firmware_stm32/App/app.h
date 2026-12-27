/* 控制与通信核心, 零寄存器/OS 依赖, STM32 与 PC SIL 共享同一份源码 */
#ifndef APP_H
#define APP_H
#include <stdint.h>
#include <stddef.h>
#include "protocol.h"
#include "can_servo.h"

typedef struct {
    uint32_t std_id;      /* CAN_SERVO_CMD_STDID (0x200) */
    uint8_t  dlc;         /* 8 */
    uint8_t  data[8];     /* 大端 int16 目标相电流码值 */
    float    iq_l_a;      /* 左轮目标转矩电流 (A), 仅调试/观测 */
    float    iq_r_a;      /* 右轮目标转矩电流 (A) */
    uint8_t  fault_cut;   /* 1 = 故障锁存已强制零电流切断输出 */
} App_CanCmd_t;

/* 平台提供: 保护并发共享数据 (裸机关中断, FreeRTOS 临界区, PC 为空) */
void App_Lock(void);
void App_Unlock(void);

void App_Init(uint16_t boot_status);
/* 通信上下文调用: 喂入上位机串口字节 */
void App_Rx(const uint8_t *data, size_t n);
/* CAN RX 回调/上下文调用: 喂入 0x201 / 0x202 伺服反馈帧 */
void App_CanRx(uint32_t std_id, const uint8_t *data, size_t dlc);
/* 每 10ms 调用一次: 执行速度外环、真实电流/堵转/过温/CAN 离线保护并产出 0x200 控制帧 */
App_CanCmd_t App_Control(uint8_t can_bus_off);
/* 通信上下文调用 (50Hz): 生成 ODOM + DEBUG 两帧, out 至少 2*PROTO_MAX_FRAME 字节 */
size_t App_Telemetry(uint8_t *out);
/* 通信上下文调用 (2Hz): 生成 METRICS 诊断帧, out 至少 PROTO_MAX_FRAME 字节 */
size_t App_TelemetryMetrics(uint8_t *out);
/* 更新运行时 DWT / 串口错误 / bxCAN 错误 / RTOS 栈水位统计 */
void App_SetRuntimeMetrics(const Proto_Metrics_t *m);
/* 取走并清零一次上位机请求的 DWT 统计重置标志 */
int App_TakeMetricsReset(void);
/* 取走并清零一次上位机请求的卡死注入目标任务编号 (0=无, 1=Control, 2=Comm, 3=Monitor) */
uint8_t App_TakeHangInject(void);
#endif
