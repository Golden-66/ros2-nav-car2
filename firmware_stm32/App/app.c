#include "app.h"
#include "config.h"
#include "pid.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265f
#define DT   ((float)CONTROL_DT_MS / 1000.0f)

/* 通信上下文写、控制上下文读: 访问共享字段必须加锁 */
static struct {
    float v, w;
    uint32_t age_ms;
    Proto_Pid_t pid;
    uint8_t pid_changed;
    uint8_t clear_fault_req;
} cmd;

/* CAN RX 写、控制上下文读: 访问共享字段必须加锁 */
static CanServo_State_t servo_l, servo_r;
static uint32_t servo_l_age_ms, servo_r_age_ms;
static uint8_t  servo_seen_l, servo_seen_r;

/* 控制上下文写、通信上下文读: 访问共享字段必须加锁 */
static Proto_Odom_t odom;
static Proto_Debug_t dbg;
static uint16_t fault_latch;

/* 仅控制上下文使用 */
static PID_Controller pid_l, pid_r;
static float ramp_l, ramp_r;
static int32_t prev_ticks_l, prev_ticks_r;
static uint32_t active_ms, stall_l_ms, stall_r_ms, oc_ms;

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
    CanServo_Reset(&servo_l);
    CanServo_Reset(&servo_r);
    servo_l_age_ms = CAN_FB_TIMEOUT_MS;
    servo_r_age_ms = CAN_FB_TIMEOUT_MS;
    servo_seen_l = servo_seen_r = 0u;

    cmd.age_ms = CMD_TIMEOUT_MS;
    tx_seq = have_rx_seq = 0u;
    rx_lost = 0u;
    boot_flags = boot_status;
    odom.status = boot_status;
    fault_latch = 0u;

    ramp_l = ramp_r = 0.0f;
    prev_ticks_l = prev_ticks_r = 0;
    active_ms = stall_l_ms = stall_r_ms = oc_ms = 0u;
    metrics_reset_req = 0u;
    hang_inject_req = 0u;

    PID_Init(&pid_l, PID_KP, PID_KI, PID_KD, SERVO_MAX_CURRENT_A, SERVO_MAX_CURRENT_A);
    PID_Init(&pid_r, PID_KP, PID_KI, PID_KD, SERVO_MAX_CURRENT_A, SERVO_MAX_CURRENT_A);
}

static void handle(const Proto_Frame_t *f) {
    /* 序号缺口即丢帧; 超过 127 视为对端重启, 不计入 */
    if (have_rx_seq) {
        uint8_t gap = (uint8_t)(f->seq - last_rx_seq - 1u);
        if (gap < 128u) rx_lost = (uint16_t)(rx_lost + gap);
    }
    last_rx_seq = f->seq;
    have_rx_seq = 1u;

    if (f->type == PROTO_TYPE_CMD && f->len == sizeof(Proto_Cmd_t)) {
        Proto_Cmd_t c;
        memcpy(&c, f->payload, sizeof c);
        if (!isfinite(c.vx) || !isfinite(c.wz)) return;
        App_Lock();
        cmd.v = c.vx;
        cmd.w = c.wz;
        cmd.age_ms = 0u;
        App_Unlock();
    } else if (f->type == PROTO_TYPE_PID && f->len == sizeof(Proto_Pid_t)) {
        Proto_Pid_t p;
        memcpy(&p, f->payload, sizeof p);
        if (!isfinite(p.kp) || !isfinite(p.ki) || !isfinite(p.kd) ||
            p.kp < 0.0f || p.ki < 0.0f || p.kd < 0.0f) return;
        App_Lock();
        cmd.pid = p;
        cmd.pid_changed = 1u;
        App_Unlock();
    } else if (f->type == PROTO_TYPE_SYS && f->len == sizeof(Proto_SysCmd_t)) {
        Proto_SysCmd_t s;
        memcpy(&s, f->payload, sizeof s);
        if (s.magic != PROTO_SYS_MAGIC) return;
        if (s.action == PROTO_SYS_CLEAR_FAULT) {
            App_Lock();
            cmd.clear_fault_req = 1u;
            App_Unlock();
        } else if (s.action == PROTO_SYS_RESET_METRICS) {
            metrics_reset_req = 1u;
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

void App_CanRx(uint32_t std_id, const uint8_t *data, size_t dlc) {
    CanServo_RawFb_t fb;
    if (!CanServo_UnpackFb(data, dlc, &fb)) return;
    if (std_id == CAN_SERVO_LEFT_STDID) {
        App_Lock();
        (void)CanServo_UpdateState(&servo_l, &fb, SERVO_AMP_PER_RAW, LEFT_MOTOR_SIGN);
        servo_l_age_ms = 0u;
        servo_seen_l = 1u;
        App_Unlock();
    } else if (std_id == CAN_SERVO_RIGHT_STDID) {
        App_Lock();
        (void)CanServo_UpdateState(&servo_r, &fb, SERVO_AMP_PER_RAW, RIGHT_MOTOR_SIGN);
        servo_r_age_ms = 0u;
        servo_seen_r = 1u;
        App_Unlock();
    }
}

static float ramp(float now, float goal) {
    float limit = (fabsf(goal) > fabsf(now) ? ACCEL_LIMIT : DECEL_LIMIT) * DT;
    float d = goal - now;
    if (d > limit) d = limit;
    if (d < -limit) d = -limit;
    return now + d;
}

static float clamp_wheel(float v) {
    return v > MAX_WHEEL_SPEED ? MAX_WHEEL_SPEED : v < -MAX_WHEEL_SPEED ? -MAX_WHEEL_SPEED : v;
}

static float clamp_iq(float iq) {
    if (!isfinite(iq)) return 0.0f;
    if (iq > SERVO_MAX_CURRENT_A) return SERVO_MAX_CURRENT_A;
    if (iq < -SERVO_MAX_CURRENT_A) return -SERVO_MAX_CURRENT_A;
    return iq;
}

App_CanCmd_t App_Control(uint8_t can_bus_off) {
    float cur_v, cur_w;
    int timeout;
    uint8_t clear_req;
    int32_t ticks_l, ticks_r;
    float iq_meas_l, iq_meas_r;
    uint8_t temp_l, temp_r;
    int can_online;

    /* 原子快照读取指令与 CAN 伺服反馈状态 */
    App_Lock();
    if (cmd.pid_changed) {
        pid_l.kp = pid_r.kp = cmd.pid.kp;
        pid_l.ki = pid_r.ki = cmd.pid.ki;
        pid_l.kd = pid_r.kd = cmd.pid.kd;
        cmd.pid_changed = 0u;
    }
    if (cmd.age_ms < CMD_TIMEOUT_MS) cmd.age_ms += CONTROL_DT_MS;
    timeout = cmd.age_ms >= CMD_TIMEOUT_MS;
    cur_v = timeout ? 0.0f : cmd.v;
    cur_w = timeout ? 0.0f : cmd.w;
    clear_req = cmd.clear_fault_req;
    cmd.clear_fault_req = 0u;

    if (servo_l_age_ms < CAN_FB_TIMEOUT_MS) servo_l_age_ms += CONTROL_DT_MS;
    if (servo_r_age_ms < CAN_FB_TIMEOUT_MS) servo_r_age_ms += CONTROL_DT_MS;
    ticks_l   = servo_l.total_ticks;
    ticks_r   = servo_r.total_ticks;
    iq_meas_l = servo_l.iq_a;
    iq_meas_r = servo_r.iq_a;
    temp_l    = servo_l.temp_c;
    temp_r    = servo_r.temp_c;
    can_online = (!can_bus_off) &&
                 servo_seen_l && servo_seen_r &&
                 (servo_l_age_ms < CAN_FB_TIMEOUT_MS) &&
                 (servo_r_age_ms < CAN_FB_TIMEOUT_MS);
    App_Unlock();

    /* 由 13-bit 多圈展开刻度计算真实轮速与里程计增量 */
    const float m_per_tick = PI_F * WHEEL_DIAMETER_M / COUNTS_PER_WHEEL_REV;
    int32_t dl = ticks_l - prev_ticks_l;
    int32_t dr = ticks_r - prev_ticks_r;
    prev_ticks_l = ticks_l;
    prev_ticks_r = ticks_r;

    float sl = (float)dl * m_per_tick / DT;
    float sr = (float)dr * m_per_tick / DT;
    float v = (sl + sr) * 0.5f;
    float w = (sr - sl) / WHEEL_TRACK_M;

    /* 1) CAN 离线 / Bus-Off 故障检测: 只要有运动意图或曾经在线后断连即触发锁存 */
    int want_move = (fabsf(cur_v) >= 1e-4f || fabsf(cur_w) >= 1e-4f);
    if (can_bus_off || ((servo_seen_l || servo_seen_r || want_move) && !can_online)) {
        fault_latch |= PROTO_ST_CAN_FAULT;
    }

    /* 2) 电机过温保护 */
    uint8_t max_temp = temp_l > temp_r ? temp_l : temp_r;
    if (max_temp >= MOTOR_MAX_TEMP_C) {
        fault_latch |= PROTO_ST_OVERTEMP;
    }

    /* 3) 真实相电流过流 & 电流堵转保护 */
    if (fabsf(iq_meas_l) >= OVERCURRENT_A || fabsf(iq_meas_r) >= OVERCURRENT_A) {
        oc_ms += CONTROL_DT_MS;
        if (oc_ms >= OVERCURRENT_DETECT_MS) fault_latch |= PROTO_ST_STALL;
    } else {
        oc_ms = 0u;
    }

    if (!(fault_latch & PROTO_ST_STALL) && active_ms >= STALL_STARTUP_BLANK_MS) {
        if (fabsf(iq_meas_l) >= STALL_CURRENT_A && fabsf(sl) <= STALL_SPEED_M_S) {
            stall_l_ms += CONTROL_DT_MS;
        } else {
            stall_l_ms = 0u;
        }
        if (fabsf(iq_meas_r) >= STALL_CURRENT_A && fabsf(sr) <= STALL_SPEED_M_S) {
            stall_r_ms += CONTROL_DT_MS;
        } else {
            stall_r_ms = 0u;
        }
        if (stall_l_ms >= STALL_DETECT_MS || stall_r_ms >= STALL_DETECT_MS) {
            fault_latch |= PROTO_ST_STALL;
        }
    }

    /* 仅当目标速度为 0、CAN 恢复在线、温度回落且收到显式清故障命令时, 才解除故障锁存 */
    if (fault_latch && clear_req && !want_move && can_online && max_temp < MOTOR_MAX_TEMP_C) {
        fault_latch = 0u;
        stall_l_ms = stall_r_ms = oc_ms = 0u;
        active_ms = 0u;
    }

    float iq_cmd_l = 0.0f, iq_cmd_r = 0.0f;
    uint8_t fault_cut = (fault_latch != 0u) ? 1u : 0u;

    if (fault_cut) {
        ramp_l = ramp_r = 0.0f;
        PID_Reset(&pid_l);
        PID_Reset(&pid_r);
        active_ms = 0u;
    } else {
        ramp_l = ramp(ramp_l, clamp_wheel(cur_v - cur_w * WHEEL_TRACK_M * 0.5f));
        ramp_r = ramp(ramp_r, clamp_wheel(cur_v + cur_w * WHEEL_TRACK_M * 0.5f));
        if (fabsf(ramp_l) < 1e-4f && fabsf(ramp_r) < 1e-4f && fabsf(sl) < 0.01f && fabsf(sr) < 0.01f) {
            PID_Reset(&pid_l);
            PID_Reset(&pid_r);
            active_ms = 0u;
            stall_l_ms = stall_r_ms = 0u;
            iq_cmd_l = iq_cmd_r = 0.0f;
        } else {
            if (active_ms < 60000u) active_ms += CONTROL_DT_MS;
            iq_cmd_l = clamp_iq(PID_Incremental_Calc(&pid_l, ramp_l, sl));
            iq_cmd_r = clamp_iq(PID_Incremental_Calc(&pid_r, ramp_r, sr));
        }
    }

    App_CanCmd_t out;
    out.std_id = CAN_SERVO_CMD_STDID;
    out.dlc = 8u;
    out.iq_l_a = iq_cmd_l;
    out.iq_r_a = iq_cmd_r;
    out.fault_cut = fault_cut;
    /* 下发到电调的原始电流需乘以各轮安装方向符号 */
    CanServo_PackCmd(out.data,
                     iq_cmd_l * (float)LEFT_MOTOR_SIGN,
                     iq_cmd_r * (float)RIGHT_MOTOR_SIGN,
                     SERVO_RAW_PER_AMP, SERVO_RAW_LIMIT);

    uint16_t st = (uint16_t)(boot_flags |
                             (timeout ? PROTO_ST_CMD_TIMEOUT : 0u) |
                             fault_latch);

    App_Lock();
    float mid = odom.yaw + w * DT * 0.5f;
    odom.x += v * DT * cosf(mid);
    odom.y += v * DT * sinf(mid);
    odom.yaw = atan2f(sinf(odom.yaw + w * DT), cosf(odom.yaw + w * DT));
    odom.vx = v;
    odom.wz = w;
    odom.status = st;
    dbg = (Proto_Debug_t){ramp_l, sl, ramp_r, sr, iq_meas_l, iq_meas_r};
    metrics.motor_temp_max_c = max_temp;
    App_Unlock();

    return out;
}

void App_SetRuntimeMetrics(const Proto_Metrics_t *m) {
    if (!m) return;
    App_Lock();
    uint8_t temp_c = metrics.motor_temp_max_c;
    metrics = *m;
    metrics.motor_temp_max_c = temp_c;
    App_Unlock();
}

int App_TakeMetricsReset(void) {
    uint8_t v = metrics_reset_req;
    metrics_reset_req = 0u;
    return (int)v;
}

uint8_t App_TakeHangInject(void) {
    uint8_t v = hang_inject_req;
    hang_inject_req = 0u;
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
    if (fault_latch) m.flags |= PROTO_METRIC_FAULT_LATCH;
    App_Unlock();
    return Proto_Pack(out, PROTO_TYPE_METRICS, tx_seq++, &m, sizeof m);
}
