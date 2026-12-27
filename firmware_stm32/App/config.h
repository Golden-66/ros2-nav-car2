/* 方案 A: STM32F407 主控 (原生 bxCAN 1Mbps) + 成品 CAN 伺服/无刷模组
 * 硬件引脚、晶振与减速比/电调型号均标注为待实板确认, 上板前逐项核对 */
#ifndef CONFIG_H
#define CONFIG_H

/* 底盘机械参数 (按实车/台架修改) */
#define WHEEL_DIAMETER_M          0.065f
#define WHEEL_TRACK_M             0.180f
#define SERVO_GEAR_RATIO          36.0f    /* 减速比 (例: M2006=36, M3508=19.2, 待实板确认) */
#define SERVO_TICKS_PER_ROTOR_REV 8192.0f  /* 13-bit 磁编码器每转刻度 */
#define COUNTS_PER_WHEEL_REV      (SERVO_TICKS_PER_ROTOR_REV * SERVO_GEAR_RATIO)

/* 伺服电流标定 (默认按 C610: +-10000 -> +-10A; C620 可改为 16384 / 20A) */
#define SERVO_RAW_LIMIT           10000
#define SERVO_RAW_PER_AMP         1000.0f  /* 下行 raw = iq_a * 1000 */
#define SERVO_AMP_PER_RAW         0.001f   /* 上行 iq_a = raw * 0.001 */
#define SERVO_MAX_CURRENT_A       8.0f     /* 速度环输出转矩电流软限幅 (A) */

/* 方向与速度外环 PID (输出单位: 目标转矩电流 Iq [A], 内环 20kHz 电流环由伺服电调执行) */
#define LEFT_MOTOR_SIGN           1
#define RIGHT_MOTOR_SIGN         -1        /* 镜像安装通常相反 */
#define PID_KP                    12.0f    /* 起步值 (A / (m/s)), 需台架整定 */
#define PID_KI                    1.5f
#define PID_KD                    0.0f

#define MAX_WHEEL_SPEED           0.8f     /* m/s */
#define ACCEL_LIMIT               1.2f     /* m/s^2 */
#define DECEL_LIMIT               2.5f     /* m/s^2 */
#define CMD_TIMEOUT_MS            500u
#define CONTROL_DT_MS             10u

/* 基于伺服真实相电流 Iq + 编码器速度 + 温度 + CAN 心跳的多级故障保护 */
#define STALL_CURRENT_A           4.0f     /* 堵转电流门限: |Iq| >= 4.0A */
#define STALL_SPEED_M_S           0.02f    /* 堵转低速门限: |v_wheel| <= 0.02 m/s */
#define STALL_DETECT_MS           500u     /* 连续满足 500ms 触发堵转锁存 */
#define STALL_STARTUP_BLANK_MS    200u     /* 静止起步前 200ms 屏蔽期 */
#define OVERCURRENT_A             7.5f     /* 瞬时过流门限: |Iq| >= 7.5A */
#define OVERCURRENT_DETECT_MS     100u     /* 过流持续 100ms 立即切断转矩并锁存 */
#define CAN_FB_TIMEOUT_MS         100u     /* 任一伺服超过 100ms 无反馈判定离线锁存 */
#define MOTOR_MAX_TEMP_C          80u      /* 电机过温锁存门限 (C) */

/* bxCAN1 引脚映射选择 (待实板确认哪个引脚组空闲, 避开 PA9/PA10 与 PB6/PB7):
 *   0 = PD0(RX) / PD1(TX)  (AF9, F407VET6 常见无冲突 CAN1 引脚)
 *   1 = PB8(RX) / PB9(TX)  (AF9)
 *   2 = PA11(RX)/ PA12(TX) (AF9, 注意可能与板载 USB OTG 冲突) */
#define CAN1_PINMAP               0

/* 1 = 使能 bxCAN 硬件内部回环自测 (无收发器/无电机时验证 1Mbps 寄存器与过滤器) */
#ifndef CAN_LOOPBACK_TEST
#define CAN_LOOPBACK_TEST         0
#endif

#endif
