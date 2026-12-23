/* 按实车修改这里 */
#ifndef BOARD_H
#define BOARD_H
#define LEFT_MOTOR_SIGN     1     /* 给正速度时轮子倒转: 改为 -1 */
#define RIGHT_MOTOR_SIGN    1
#define LEFT_ENCODER_SIGN   1     /* 向前推车时速度为负: 改为 -1 */
#define RIGHT_ENCODER_SIGN -1     /* 两电机镜像安装, 通常相反 */
#define PID_KP            400.0f  /* 起步值, 必须实车整定 */
#define PID_KI             30.0f
#define PID_KD              0.0f
#define CMD_TIMEOUT_MS      500   /* 超时未收到指令则停车 */
#endif
