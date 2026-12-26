#include "app.h"
#include "config.h"
#include "pid.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265f
#define DT   (CONTROL_DT_MS / 1000.0f)

/* 主循环写、控制中断读: 写时必须加锁 */
static struct {
    float v, w;
    uint32_t age_ms;
    Proto_Pid_t pid;
    uint8_t pid_changed;
} cmd;

/* 控制中断写、主循环读: 读时必须加锁 */
static Proto_Odom_t odom;
static Proto_Debug_t dbg;

/* 仅控制中断使用 */
static PID_Controller pid_l, pid_r;
static float ramp_l, ramp_r;

/* 仅主循环使用 */
static Proto_Parser_t parser;
static uint8_t tx_seq, last_rx_seq, have_rx_seq;
static uint16_t rx_lost, boot_flags;

void App_Init(uint16_t boot_status) {
    memset(&cmd, 0, sizeof cmd);
    memset(&odom, 0, sizeof odom);
    memset(&dbg, 0, sizeof dbg);
    memset(&parser, 0, sizeof parser);
    cmd.age_ms = CMD_TIMEOUT_MS;
    tx_seq = have_rx_seq = 0;
    rx_lost = 0;
    boot_flags = boot_status;
    ramp_l = ramp_r = 0.0f;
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
            p.kp < 0 || p.ki < 0 || p.kd < 0) return;
        App_Lock();
        cmd.pid = p;
        cmd.pid_changed = 1;
        App_Unlock();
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
    if (u > 0) u += PWM_DEADBAND;
    if (u < 0) u -= PWM_DEADBAND;
    if (u > PWM_MAX) u = PWM_MAX;
    if (u < -PWM_MAX) u = -PWM_MAX;
    return (int16_t)u;
}

static float clamp_wheel(float v) {
    return v > MAX_WHEEL_SPEED ? MAX_WHEEL_SPEED : v < -MAX_WHEEL_SPEED ? -MAX_WHEEL_SPEED : v;
}

App_Motor_t App_Control(int16_t left_counts, int16_t right_counts) {
    const float m_per_count = PI_F * WHEEL_DIAMETER_M / COUNTS_PER_REV;
    float sl = left_counts * m_per_count / DT;
    float sr = right_counts * m_per_count / DT;
    float v = (sl + sr) / 2.0f, w = (sr - sl) / WHEEL_TRACK_M;

    float mid = odom.yaw + w * DT / 2.0f;
    odom.x += v * DT * cosf(mid);
    odom.y += v * DT * sinf(mid);
    odom.yaw = atan2f(sinf(odom.yaw + w * DT), cosf(odom.yaw + w * DT));
    odom.vx = v;
    odom.wz = w;

    /* 本中断不会被主循环打断, 主循环写 cmd 时已关中断, 这里无需加锁 */
    if (cmd.pid_changed) {
        pid_l.kp = pid_r.kp = cmd.pid.kp;
        pid_l.ki = pid_r.ki = cmd.pid.ki;
        pid_l.kd = pid_r.kd = cmd.pid.kd;
        cmd.pid_changed = 0;
    }
    if (cmd.age_ms < CMD_TIMEOUT_MS) cmd.age_ms += CONTROL_DT_MS;
    int timeout = cmd.age_ms >= CMD_TIMEOUT_MS;
    float tv = timeout ? 0.0f : cmd.v, tw = timeout ? 0.0f : cmd.w;
    ramp_l = ramp(ramp_l, clamp_wheel(tv - tw * WHEEL_TRACK_M / 2.0f));
    ramp_r = ramp(ramp_r, clamp_wheel(tv + tw * WHEEL_TRACK_M / 2.0f));
    odom.status = (uint16_t)(boot_flags | (timeout ? PROTO_ST_CMD_TIMEOUT : 0));

    App_Motor_t out = {0, 0, 0};
    if (fabsf(ramp_l) < 1e-4f && fabsf(ramp_r) < 1e-4f) {
        PID_Reset(&pid_l);
        PID_Reset(&pid_r);
        out.brake = 1;                       /* 目标为 0: 短路刹车 */
    } else {
        out.left = wheel(&pid_l, ramp_l, sl);
        out.right = wheel(&pid_r, ramp_r, sr);
    }
    dbg = (Proto_Debug_t){ramp_l, sl, ramp_r, sr, out.left, out.right};
    return out;
}

size_t App_Telemetry(uint8_t *out) {
    App_Lock();
    Proto_Odom_t o = odom;
    Proto_Debug_t d = dbg;
    App_Unlock();
    o.rx_lost = rx_lost;
    size_t n = Proto_Pack(out, PROTO_TYPE_ODOM, tx_seq++, &o, sizeof o);
    n += Proto_Pack(out + n, PROTO_TYPE_DEBUG, tx_seq++, &d, sizeof d);
    return n;
}
