#include "app.h"
#include "config.h"
#include "pid.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI_F 3.14159265f
#define DT   (CONTROL_DT_MS / 1000.0f)

/* 通信上下文写、控制上下文读: 写/读共享字段必须加锁 */
static struct {
    float v, w;
    uint32_t age_ms;
    Proto_Pid_t pid;
    uint8_t pid_changed;
    uint8_t clear_fault_req;
} cmd;

/* 控制上下文写、通信上下文读: 访问时必须加锁 */
static Proto_Odom_t odom;
static Proto_Debug_t dbg;
static uint8_t stall_latched;

/* 仅控制上下文使用 */
static PID_Controller pid_l, pid_r;
static float ramp_l, ramp_r;
static int16_t prev_pwm_l, prev_pwm_r;
static uint32_t active_ms, stall_l_ms, stall_r_ms;

/* 仅通信/监控上下文使用 */
static Proto_Parser_t parser;
static Proto_Metrics_t metrics;
static uint8_t tx_seq, last_rx_seq, have_rx_seq;
static uint16_t rx_lost, boot_flags;
static uint8_t metrics_reset_req, hang_inject_req;

void App_Init(uint16_t boot_status) {
    memset(&cmd, 0, sizeof cmd);
    memset(&odom, 0, sizeof odom);
    memset(&dbg, 0, sizeof dbg);
    memset(&parser, 0, sizeof parser);
    memset(&metrics, 0, sizeof metrics);
    cmd.age_ms = CMD_TIMEOUT_MS;
    tx_seq = have_rx_seq = 0;
    rx_lost = 0;
    boot_flags = boot_status;
    odom.status = boot_status;
    ramp_l = ramp_r = 0.0f;
    prev_pwm_l = prev_pwm_r = 0;
    active_ms = stall_l_ms = stall_r_ms = 0;
    stall_latched = 0;
    metrics_reset_req = 0;
    hang_inject_req = 0;
    PID_Init(&pid_l, PID_KP, PID_KI, PID_KD, 300.0f, PWM_MAX);
    PID_Init(&pid_r, PID_KP, PID_KI, PID_KD, 300.0f, PWM_MAX);
}

static void handle(const Proto_Frame_t *f) {
    /* 序号缺口即丢帧; 超过 127 视为对端重启, 不计入 */
    if (have_rx_seq) {
        uint8_t gap = (uint8_t)(f->seq - last_rx_seq - 1);
        if (gap < 128) rx_lost = (uint16_t)(rx_lost + gap);
    }
    last_rx_seq = f->seq;
    have_rx_seq = 1;

    if (f->type == PROTO_TYPE_CMD && f->len == sizeof(Proto_Cmd_t)) {
        Proto_Cmd_t c;
        memcpy(&c, f->payload, sizeof c);
        if (!isfinite(c.vx) || !isfinite(c.wz)) return;
        App_Lock();
        cmd.v = c.vx;
        cmd.w = c.wz;
        cmd.age_ms = 0;
        App_Unlock();
    } else if (f->type == PROTO_TYPE_PID && f->len == sizeof(Proto_Pid_t)) {
        Proto_Pid_t p;
        memcpy(&p, f->payload, sizeof p);
        if (!isfinite(p.kp) || !isfinite(p.ki) || !isfinite(p.kd) ||
            p.kp < 0.0f || p.ki < 0.0f || p.kd < 0.0f) return;
        App_Lock();
        cmd.pid = p;
        cmd.pid_changed = 1;
        App_Unlock();
    } else if (f->type == PROTO_TYPE_SYS && f->len == sizeof(Proto_SysCmd_t)) {
        Proto_SysCmd_t s;
        memcpy(&s, f->payload, sizeof s);
        if (s.magic != PROTO_SYS_MAGIC) return;
        if (s.action == PROTO_SYS_CLEAR_FAULT) {
            App_Lock();
            cmd.clear_fault_req = 1;
            App_Unlock();
        } else if (s.action == PROTO_SYS_RESET_METRICS) {
            metrics_reset_req = 1;
        } else if (s.action == PROTO_SYS_INJECT_HANG && s.arg >= 1u && s.arg <= 3u) {
            hang_inject_req = s.arg;
        }
    }
}

void App_Rx(const uint8_t *data, size_t n) {
    Proto_Frame_t f;
    for (size_t i = 0; i < n; i++)
        if (Proto_Parse(&parser, data[i], &f)) handle(&f);
}

static float ramp(float now, float goal) {
    float limit = (fabsf(goal) > fabsf(now) ? ACCEL_LIMIT : DECEL_LIMIT) * DT;
    float d = goal - now;
    if (d > limit) d = limit;
    if (d < -limit) d = -limit;
    return now + d;
}

static int16_t wheel(PID_Controller *pid, float target, float meas) {
    float u = PID_Incremental_Calc(pid, target, meas);
    if (u > 0.0f) u += PWM_DEADBAND;
    if (u < 0.0f) u -= PWM_DEADBAND;
    if (u > PWM_MAX) u = PWM_MAX;
    if (u < -PWM_MAX) u = -PWM_MAX;
    return (int16_t)u;
}

static float clamp_wheel(float v) {
    return v > MAX_WHEEL_SPEED ? MAX_WHEEL_SPEED : v < -MAX_WHEEL_SPEED ? -MAX_WHEEL_SPEED : v;
}

static int abs16(int16_t x) {
    return x < 0 ? -(int)x : (int)x;
}

App_Motor_t App_Control(int16_t left_counts, int16_t right_counts) {
    const float m_per_count = PI_F * WHEEL_DIAMETER_M / COUNTS_PER_REV;
    float sl = (float)left_counts * m_per_count / DT;
    float sr = (float)right_counts * m_per_count / DT;
    float v = (sl + sr) * 0.5f, w = (sr - sl) / WHEEL_TRACK_M;

    float cur_v, cur_w;
    int timeout;
    uint8_t clear_req;

    /* 统一加锁读取/更新共享命令, 同时兼容裸机中断与 FreeRTOS 多任务 */
    App_Lock();
    if (cmd.pid_changed) {
        pid_l.kp = pid_r.kp = cmd.pid.kp;
        pid_l.ki = pid_r.ki = cmd.pid.ki;
        pid_l.kd = pid_r.kd = cmd.pid.kd;
        cmd.pid_changed = 0;
    }
    if (cmd.age_ms < CMD_TIMEOUT_MS) cmd.age_ms += CONTROL_DT_MS;
    timeout = cmd.age_ms >= CMD_TIMEOUT_MS;
    cur_v = timeout ? 0.0f : cmd.v;
    cur_w = timeout ? 0.0f : cmd.w;
    clear_req = cmd.clear_fault_req;
    cmd.clear_fault_req = 0;
    App_Unlock();

    /* 仅当目标速度为 0 (或超时) 且收到显式清故障命令时, 才解除堵转锁存 */
    if (stall_latched && clear_req && fabsf(cur_v) < 1e-4f && fabsf(cur_w) < 1e-4f) {
        stall_latched = 0;
        stall_l_ms = stall_r_ms = 0;
        active_ms = 0;
    }

    /* 堵转判定: 高 PWM 且编码器增量极低并连续超过 STALL_DETECT_MS */
    if (!stall_latched && active_ms >= STALL_STARTUP_BLANK_MS) {
        if (abs16(prev_pwm_l) >= STALL_PWM_THRESH && abs16(left_counts) <= STALL_MIN_TICKS) {
            stall_l_ms += CONTROL_DT_MS;
        } else {
            stall_l_ms = 0;
        }
        if (abs16(prev_pwm_r) >= STALL_PWM_THRESH && abs16(right_counts) <= STALL_MIN_TICKS) {
            stall_r_ms += CONTROL_DT_MS;
        } else {
            stall_r_ms = 0;
        }
        if (stall_l_ms >= STALL_DETECT_MS || stall_r_ms >= STALL_DETECT_MS) {
            stall_latched = 1;
        }
    }

    App_Motor_t out = {0, 0, 0, 0};
    if (stall_latched) {
        ramp_l = ramp_r = 0.0f;
        PID_Reset(&pid_l);
        PID_Reset(&pid_r);
        prev_pwm_l = prev_pwm_r = 0;
        active_ms = 0;
        out.disable = 1;                     /* 堵转锁存: 拉低 TB6612 STBY 切断动力 */
    } else {
        ramp_l = ramp(ramp_l, clamp_wheel(cur_v - cur_w * WHEEL_TRACK_M * 0.5f));
        ramp_r = ramp(ramp_r, clamp_wheel(cur_v + cur_w * WHEEL_TRACK_M * 0.5f));
        if (fabsf(ramp_l) < 1e-4f && fabsf(ramp_r) < 1e-4f) {
            PID_Reset(&pid_l);
            PID_Reset(&pid_r);
            prev_pwm_l = prev_pwm_r = 0;
            active_ms = 0;
            stall_l_ms = stall_r_ms = 0;
            out.brake = 1;                   /* 正常目标为 0: 短路刹车 */
        } else {
            if (active_ms < 60000u) active_ms += CONTROL_DT_MS;
            out.left = wheel(&pid_l, ramp_l, sl);
            out.right = wheel(&pid_r, ramp_r, sr);
            prev_pwm_l = out.left;
            prev_pwm_r = out.right;
        }
    }

    uint16_t st = (uint16_t)(boot_flags |
                             (timeout ? PROTO_ST_CMD_TIMEOUT : 0u) |
                             (stall_latched ? PROTO_ST_STALL : 0u));

    App_Lock();
    float mid = odom.yaw + w * DT * 0.5f;
    odom.x += v * DT * cosf(mid);
    odom.y += v * DT * sinf(mid);
    odom.yaw = atan2f(sinf(odom.yaw + w * DT), cosf(odom.yaw + w * DT));
    odom.vx = v;
    odom.wz = w;
    odom.status = st;
    dbg = (Proto_Debug_t){ramp_l, sl, ramp_r, sr, (float)out.left, (float)out.right};
    App_Unlock();

    return out;
}

void App_SetRuntimeMetrics(const Proto_Metrics_t *m) {
    if (!m) return;
    App_Lock();
    metrics = *m;
    App_Unlock();
}

int App_TakeMetricsReset(void) {
    uint8_t v = metrics_reset_req;
    metrics_reset_req = 0;
    return (int)v;
}

uint8_t App_TakeHangInject(void) {
    uint8_t v = hang_inject_req;
    hang_inject_req = 0;
    return v;
}

size_t App_Telemetry(uint8_t *out) {
    App_Lock();
    Proto_Odom_t o = odom;
    Proto_Debug_t d = dbg;
    uint16_t uerr = metrics.uart_errors;
    uint16_t mflags = metrics.flags;
    App_Unlock();

    o.rx_lost = rx_lost;
    if (mflags & PROTO_METRIC_RTOS) o.status |= PROTO_ST_RTOS;
    if (uerr > 0u) o.status |= PROTO_ST_UART_ERR;

    size_t n = Proto_Pack(out, PROTO_TYPE_ODOM, tx_seq++, &o, sizeof o);
    n += Proto_Pack(out + n, PROTO_TYPE_DEBUG, tx_seq++, &d, sizeof d);
    return n;
}

size_t App_TelemetryMetrics(uint8_t *out) {
    App_Lock();
    Proto_Metrics_t m = metrics;
    if (stall_latched) m.flags |= PROTO_METRIC_STALL_LATCH;
    App_Unlock();
    return Proto_Pack(out, PROTO_TYPE_METRICS, tx_seq++, &m, sizeof m);
}
