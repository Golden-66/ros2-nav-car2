/* 按实车修改 */
#ifndef CONFIG_H
#define CONFIG_H
#define WHEEL_DIAMETER_M    0.065f
#define WHEEL_TRACK_M       0.180f
#define COUNTS_PER_REV      1560.0f     /* 13线 * 减速比30 * 4倍频 */
#define LEFT_MOTOR_SIGN     1
#define RIGHT_MOTOR_SIGN    1
#define LEFT_ENCODER_SIGN   1
#define RIGHT_ENCODER_SIGN -1
#define PID_KP              400.0f      /* 起步值, 需台架整定 */
#define PID_KI              30.0f
#define PID_KD              0.0f
#define PWM_MAX             1000
#define PWM_DEADBAND        0           /* 台架实测电机起转 PWM 后填写 */
#define MAX_WHEEL_SPEED     0.6f        /* m/s */
#define ACCEL_LIMIT         1.0f        /* m/s^2 */
#define DECEL_LIMIT         2.0f        /* m/s^2 */
#define CMD_TIMEOUT_MS      500
#define CONTROL_DT_MS       10
#endif
