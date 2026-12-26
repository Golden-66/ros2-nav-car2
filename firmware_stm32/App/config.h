/* 按实车修改 (硬件引脚与电平项均标为待实板确认, 烧录前逐项核实) */
#ifndef CONFIG_H
#define CONFIG_H

/* 底盘机械参数 */
#define WHEEL_DIAMETER_M         0.065f
#define WHEEL_TRACK_M            0.180f
#define COUNTS_PER_REV           1560.0f  /* 13线 * 减速比30 * 4倍频 */

/* 方向与控制参数 */
#define LEFT_MOTOR_SIGN          1
#define RIGHT_MOTOR_SIGN         1
#define LEFT_ENCODER_SIGN        1
#define RIGHT_ENCODER_SIGN      -1
#define PID_KP                   400.0f   /* 起步值, 需台架整定 */
#define PID_KI                   30.0f
#define PID_KD                   0.0f
#define PWM_MAX                  1000
#define PWM_DEADBAND             0        /* 台架实测电机起转 PWM 后填写 */
#define MAX_WHEEL_SPEED          0.6f     /* m/s */
#define ACCEL_LIMIT              1.0f     /* m/s^2 */
#define DECEL_LIMIT              2.0f     /* m/s^2 */
#define CMD_TIMEOUT_MS           500
#define CONTROL_DT_MS            10

/* TB6612 无电流反馈, 使用 PWM 占空比 + 编码器增量联合判定堵转 (台架实测校准) */
#define STALL_PWM_THRESH         600      /* |pwm| >= 600/1000 (60% 占空比) */
#define STALL_MIN_TICKS          1        /* 10ms 周期内 |delta_cnt| <= 1 脉冲 (~0.013 m/s) */
#define STALL_DETECT_MS          500      /* 连续满足条件 500ms 触发锁存并拉低 STBY */
#define STALL_STARTUP_BLANK_MS   200      /* 静止起步前 200ms 屏蔽期, 防静摩擦误判 */

/* 硬件引脚假设 (待实板确认):
 * PA9 当作被板载 CH340 / USB VBUS 占用, 默认避开 PA9:
 *   1 = 右电机 TIM1_CH2 改用 PE11 (AF1, 待实板确认是否空闲)
 *   0 = 仅用于旧板临时回退 PA9 (不推荐) */
#define MOTOR_USE_PE11_FOR_PWMB  1

/* 编码器引脚上拉策略 (编码器输出电平待实板确认, 默认关闭内部上拉防 5V 推挽倒灌):
 *   0 = 无内部上拉 (适用 3.3V 推挽, 或 5V 推挽直连耐 5V 引脚时必须设为 0)
 *   1 = 开启内部 3.3V 上拉 (仅适用开漏 OC 且无外部上拉时) */
#define ENCODER_INTERNAL_PULLUP  0

#endif
