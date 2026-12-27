/* CAN 2.0A (1 Mbps) 无刷伺服/FOC 模组协议编解码 (零硬件依赖, STM32 与 PC SIL 共用)
 * 默认适配工业/机器人常用 C610/C620 (M2006/M3508) 标准报文格式:
 *   下行控制帧 StdId=0x200 (DLC=8, 大端 int16): [ch1_iq_raw, ch2_iq_raw, 0, 0]
 *   上行反馈帧 StdId=0x201(左)/0x202(右) (DLC=8, 大端):
 *     [0..1] uint16 转子机械角 0..8191 (13-bit 磁编码器)
 *     [2..3] int16  转子转速 rpm
 *     [4..5] int16  真实转矩电流 iq_raw
 *     [6]    uint8  电机温度 C (C620 有效, C610 为 0)
 *     [7]    uint8  保留
 * 其他 CAN 伺服 (ODrive / 达妙 / CANopen) 只需替换本模块编解码函数, App 控制核无需改动。 */
#ifndef CAN_SERVO_H
#define CAN_SERVO_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

#define CAN_SERVO_CMD_STDID    0x200u
#define CAN_SERVO_LEFT_STDID   0x201u
#define CAN_SERVO_RIGHT_STDID  0x202u
#define CAN_SERVO_ANGLE_MOD    8192

typedef struct {
    uint16_t angle_raw;     /* 0..8191 */
    int16_t  rpm;           /* 转子转速 rpm */
    int16_t  iq_raw;        /* 原始电流反馈码值 */
    uint8_t  temp_c;        /* 电机温度 C */
} CanServo_RawFb_t;

typedef struct {
    uint8_t  inited;
    uint16_t last_angle;
    int32_t  total_ticks;   /* 展开后的连续多圈转子刻度 (8192/圈) */
    int16_t  rpm;
    float    iq_a;          /* 真实相电流 Iq (A) */
    uint8_t  temp_c;
    uint32_t rx_count;
} CanServo_State_t;

void CanServo_Reset(CanServo_State_t *st);

/* 打包 0x200 控制帧: iq_l_a/iq_r_a 为目标转矩电流 (A), scale_raw_per_a 为满量程比例 */
void CanServo_PackCmd(uint8_t out[8], float iq_l_a, float iq_r_a,
                      float scale_raw_per_a, int16_t raw_limit);

/* 解包 0x201/0x202 8 字节反馈帧; 成功返回 1 */
int CanServo_UnpackFb(const uint8_t in[8], size_t dlc, CanServo_RawFb_t *fb);

/* 喂入一帧反馈: 完成 13-bit 跨零多圈展开并更新真实电流/转速/温度, 返回本次刻度增量 */
int32_t CanServo_UpdateState(CanServo_State_t *st, const CanServo_RawFb_t *fb,
                             float amp_per_raw, int sign);

#ifdef __cplusplus
}
#endif
#endif
