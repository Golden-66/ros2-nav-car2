#include "pid.h"
#include <math.h>

void PID_Init(PID_Controller *pid, float kp, float ki, float kd, float max_integral, float max_output) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->max_integral = max_integral;
    pid->max_output = max_output;

    PID_Reset(pid);
}

void PID_Reset(PID_Controller *pid) {
    pid->target_val = 0.0f;
    pid->actual_val = 0.0f;
    pid->err = 0.0f;
    pid->err_last = 0.0f;
    pid->err_prev = 0.0f;
    pid->actual_last = 0.0f;
    pid->actual_prev = 0.0f;
    pid->integral = 0.0f;
    pid->output = 0.0f;
}

/* 增量式 PID (微分先行: 微分作用在测量值上, 避免目标阶跃引起微分冲击) */
float PID_Incremental_Calc(PID_Controller *pid, float target, float actual) {
    if (!isfinite(target) || !isfinite(actual)) {
        PID_Reset(pid);
        return 0.0f;
    }

    pid->target_val = target;
    pid->actual_val = actual;
    pid->err = target - actual;

    float p_term = pid->kp * (pid->err - pid->err_last);
    float i_term = pid->ki * pid->err;
    float d_term = -pid->kd * (actual - 2.0f * pid->actual_last + pid->actual_prev);

    /* 条件积分抗饱和: 输出已顶满时不再往饱和方向累加积分项 */
    if ((pid->output >= pid->max_output && i_term > 0.0f) ||
        (pid->output <= -pid->max_output && i_term < 0.0f)) {
        i_term = 0.0f;
    }

    pid->output += p_term + i_term + d_term;

    if (pid->output > pid->max_output) {
        pid->output = pid->max_output;
    } else if (pid->output < -pid->max_output) {
        pid->output = -pid->max_output;
    }

    pid->err_prev = pid->err_last;
    pid->err_last = pid->err;
    pid->actual_prev = pid->actual_last;
    pid->actual_last = actual;

    return pid->output;
}

/* 位置式 PID */
float PID_Positional_Calc(PID_Controller *pid, float target, float actual) {
    if (!isfinite(target) || !isfinite(actual)) {
        PID_Reset(pid);
        return 0.0f;
    }

    pid->target_val = target;
    pid->actual_val = actual;
    pid->err = target - actual;

    pid->integral += pid->err;
    if (pid->integral > pid->max_integral) {
        pid->integral = pid->max_integral;
    } else if (pid->integral < -pid->max_integral) {
        pid->integral = -pid->max_integral;
    }

    pid->output = pid->kp * pid->err
                + pid->ki * pid->integral
                - pid->kd * (actual - pid->actual_last);

    if (pid->output > pid->max_output) {
        pid->output = pid->max_output;
    } else if (pid->output < -pid->max_output) {
        pid->output = -pid->max_output;
    }

    pid->err_last = pid->err;
    pid->actual_last = actual;
    return pid->output;
}
