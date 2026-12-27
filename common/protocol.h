/* 帧: 5A A5 | type | seq | len | payload[len] | CRC16(小端)
 * CRC16-CCITT-FALSE, 覆盖 type..payload; 多字节数据均为小端。 */
#ifndef PROTOCOL_H
#define PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_TYPE_CMD     0x01   /* Proto_Cmd_t     上位机 -> 下位机 */
#define PROTO_TYPE_ODOM    0x02   /* Proto_Odom_t    下位机 -> 上位机 */
#define PROTO_TYPE_DEBUG   0x03   /* Proto_Debug_t   下位机 -> 上位机 (速度+真实相电流 Iq) */
#define PROTO_TYPE_PID     0x04   /* Proto_Pid_t     上位机 -> 下位机 */
#define PROTO_TYPE_METRICS 0x05   /* Proto_Metrics_t 下位机 -> 上位机 (DWT/CAN/串口/栈水位) */
#define PROTO_TYPE_SYS     0x06   /* Proto_SysCmd_t  上位机 -> 下位机 (清故障/重置/卡死注入) */
#define PROTO_MAX_PAYLOAD  32
#define PROTO_MAX_FRAME    (PROTO_MAX_PAYLOAD + 7)

#define PROTO_ST_CMD_TIMEOUT 0x01u
#define PROTO_ST_HSE_FAILED  0x02u
#define PROTO_ST_IWDG_RESET  0x04u
#define PROTO_ST_STALL       0x08u  /* 真实电流堵转/过流锁存 */
#define PROTO_ST_RTOS        0x10u  /* 全静态 FreeRTOS 模式 */
#define PROTO_ST_UART_ERR    0x20u  /* 串口硬件错误 */
#define PROTO_ST_CAN_FAULT   0x40u  /* CAN 伺服离线或 Bus-Off 锁存 */
#define PROTO_ST_OVERTEMP    0x80u  /* 电机过温锁存 */

#define PROTO_SYS_MAGIC          0xA55Au
#define PROTO_SYS_CLEAR_FAULT    0x01u  /* 目标速度为 0 且 CAN 在线时解除故障锁存 */
#define PROTO_SYS_RESET_METRICS  0x02u  /* 清零 DWT 最大偏差/WCET/采样计数 */
#define PROTO_SYS_INJECT_HANG    0x03u  /* arg: 1=Control, 2=Comm, 3=Monitor 验证位图看门狗 */

#define PROTO_METRIC_RTOS        0x01u
#define PROTO_METRIC_FAULT_LATCH 0x02u
#define PROTO_METRIC_CAN_BUSOFF  0x04u

typedef struct { float vx, wz; } Proto_Cmd_t;
typedef struct { float vx, wz, x, y, yaw; uint16_t rx_lost, status; } Proto_Odom_t;
typedef struct { float target_l, meas_l, target_r, meas_r, iq_l_a, iq_r_a; } Proto_Debug_t;
typedef struct { float kp, ki, kd; } Proto_Pid_t;
typedef struct {
    uint32_t samples;           /* 已统计控制周期数 (乘 10ms 即连续测试时长) */
    uint32_t period_max_err_us; /* 10ms 控制周期最大偏差 |dt - 10000us| (us) */
    uint32_t wcet_us;           /* 控制逻辑最大执行时间 (us) */
    uint16_t uart_errors;       /* 串口 ORE/FE/NE/PE 累计 */
    uint16_t can_errors;        /* bxCAN 错误/邮箱满丢帧累计 */
    uint16_t stack_min_ctrl;    /* ControlTask 栈最低剩余 (words, 裸机为 0) */
    uint16_t stack_min_comm;    /* CommTask 栈最低剩余 (words, 裸机为 0) */
    uint16_t stack_min_mon;     /* MonitorTask 栈最低剩余 (words, 裸机为 0) */
    uint16_t flags;             /* PROTO_METRIC_* */
    uint8_t  can_bus_off_cnt;   /* bxCAN Bus-Off 脱离恢复次数 */
    uint8_t  motor_temp_max_c;  /* 双轮最高电机温度 (C) */
    uint16_t reserved;
} Proto_Metrics_t;
typedef struct {
    uint8_t  action;
    uint8_t  arg;
    uint16_t magic;
} Proto_SysCmd_t;

#if defined(__cplusplus)
static_assert(sizeof(Proto_Cmd_t) == 8, "Proto_Cmd_t size mismatch");
static_assert(sizeof(Proto_Odom_t) == 24, "Proto_Odom_t size mismatch");
static_assert(sizeof(Proto_Debug_t) == 24, "Proto_Debug_t size mismatch");
static_assert(sizeof(Proto_Pid_t) == 12, "Proto_Pid_t size mismatch");
static_assert(sizeof(Proto_Metrics_t) == 28, "Proto_Metrics_t size mismatch");
static_assert(sizeof(Proto_SysCmd_t) == 4, "Proto_SysCmd_t size mismatch");
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(Proto_Cmd_t) == 8, "Proto_Cmd_t size mismatch");
_Static_assert(sizeof(Proto_Odom_t) == 24, "Proto_Odom_t size mismatch");
_Static_assert(sizeof(Proto_Debug_t) == 24, "Proto_Debug_t size mismatch");
_Static_assert(sizeof(Proto_Pid_t) == 12, "Proto_Pid_t size mismatch");
_Static_assert(sizeof(Proto_Metrics_t) == 28, "Proto_Metrics_t size mismatch");
_Static_assert(sizeof(Proto_SysCmd_t) == 4, "Proto_SysCmd_t size mismatch");
#endif

typedef struct {
    uint8_t type, seq, len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} Proto_Frame_t;

typedef struct {
    uint8_t  buf[PROTO_MAX_FRAME];
    size_t   len;
    uint32_t crc_errors;
} Proto_Parser_t;

uint16_t Proto_Crc16(const uint8_t *data, size_t n);
/* out 至少 PROTO_MAX_FRAME 字节; 返回帧长, payload 过长返回 0 */
size_t Proto_Pack(uint8_t *out, uint8_t type, uint8_t seq, const void *payload, uint8_t len);
/* 逐字节输入; 得到一帧完整且 CRC 正确的数据时返回 1 */
int Proto_Parse(Proto_Parser_t *p, uint8_t byte, Proto_Frame_t *frame);

#ifdef __cplusplus
}
#endif
#endif
