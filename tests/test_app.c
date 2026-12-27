#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app.h"
#include "config.h"
#include "pid.h"

static int locked;
void App_Lock(void) { assert(!locked); locked = 1; }
void App_Unlock(void) { assert(locked); locked = 0; }

static void send_cmd(float v, float w, uint8_t seq) {
    Proto_Cmd_t c = {v, w};
    uint8_t b[PROTO_MAX_FRAME];
    App_Rx(b, Proto_Pack(b, PROTO_TYPE_CMD, seq, &c, sizeof c));
}

static void send_sys(uint8_t action, uint8_t arg, uint16_t magic, uint8_t seq) {
    Proto_SysCmd_t s = {action, arg, magic};
    uint8_t b[PROTO_MAX_FRAME];
    App_Rx(b, Proto_Pack(b, PROTO_TYPE_SYS, seq, &s, sizeof s));
}

static void feed_servo(uint32_t std_id, uint16_t angle, int16_t rpm, int16_t iq_raw, uint8_t temp) {
    uint8_t d[8] = {
        (uint8_t)(angle >> 8), (uint8_t)(angle & 0xFFu),
        (uint8_t)((uint16_t)rpm >> 8), (uint8_t)((uint16_t)rpm & 0xFFu),
        (uint8_t)((uint16_t)iq_raw >> 8), (uint8_t)((uint16_t)iq_raw & 0xFFu),
        temp, 0u
    };
    App_CanRx(std_id, d, 8u);
}

static void feed_both_idle(uint16_t ang_l, uint16_t ang_r, int16_t iq_l, int16_t iq_r, uint8_t temp) {
    feed_servo(CAN_SERVO_LEFT_STDID,  ang_l, 0, (int16_t)(iq_l * LEFT_MOTOR_SIGN), temp);
    feed_servo(CAN_SERVO_RIGHT_STDID, ang_r, 0, (int16_t)(iq_r * RIGHT_MOTOR_SIGN), temp);
}

static Proto_Odom_t read_odom(void) {
    uint8_t out[2 * PROTO_MAX_FRAME];
    size_t n = App_Telemetry(out);
    Proto_Parser_t p = {0};
    Proto_Frame_t f;
    Proto_Odom_t o = {0};
    int got = 0;
    for (size_t i = 0; i < n; i++) {
        if (Proto_Parse(&p, out[i], &f) && f.type == PROTO_TYPE_ODOM) {
            memcpy(&o, f.payload, sizeof o);
            got = 1;
        }
    }
    assert(got);
    return o;
}

static Proto_Metrics_t read_metrics(void) {
    uint8_t out[PROTO_MAX_FRAME];
    size_t n = App_TelemetryMetrics(out);
    Proto_Parser_t p = {0};
    Proto_Frame_t f;
    Proto_Metrics_t m = {0};
    int got = 0;
    for (size_t i = 0; i < n; i++) {
        if (Proto_Parse(&p, out[i], &f) && f.type == PROTO_TYPE_METRICS) {
            memcpy(&m, f.payload, sizeof m);
            got = 1;
        }
    }
    assert(got);
    return m;
}

static void test_basic_and_odom(void) {
    App_Init(0);
    feed_both_idle(0, 0, 0, 0, 30);
    App_CanCmd_t c = App_Control(0);
    assert(c.std_id == CAN_SERVO_CMD_STDID && c.dlc == 8 && !c.fault_cut && fabsf(c.iq_l_a) < 1e-4f);

    send_cmd(0.3f, 0.0f, 0);
    feed_both_idle(0, 0, 0, 0, 30);
    c = App_Control(0);
    assert(!c.fault_cut && c.iq_l_a > 0.0f && c.iq_r_a > 0.0f);

    /* 序号缺口 1、2 丢失 */
    send_cmd(0.3f, 0.0f, 3);
    assert(read_odom().rx_lost == 2);

    /* 指令超时: 速度归零并置位 CMD_TIMEOUT */
    for (int i = 0; i < 80; i++) {
        feed_both_idle(0, 0, 0, 0, 30);
        c = App_Control(0);
    }
    assert(!c.fault_cut && (read_odom().status & PROTO_ST_CMD_TIMEOUT));

    /* 多圈编码器里程计积分验证 (左右轮各前进 100 拍 x 1000 ticks = 100000 ticks) */
    App_Init(0);
    uint16_t al = 0, ar = 0;
    feed_both_idle(al, ar, 0, 0, 30);
    App_Control(0);
    for (int i = 0; i < 100; i++) {
        al = (uint16_t)((al + 1000u) % 8192u);
        ar = (uint16_t)((ar + 8192u - 1000u) % 8192u); /* 右轮符号 -1 */
        feed_both_idle(al, ar, 500, 500, 30);
        App_Control(0);
    }
    float want = 100000.0f * 3.14159265f * WHEEL_DIAMETER_M / COUNTS_PER_WHEEL_REV;
    Proto_Odom_t o = read_odom();
    assert(fabsf(o.x - want) < 1e-3f && fabsf(o.y) < 1e-5f);
}

static void test_real_current_stall_and_clear(void) {
    App_Init(0);
    uint8_t seq = 0;
    feed_both_idle(0, 0, 0, 0, 32);
    App_Control(0);

    /* 持续给速度指令, 伺服反馈真实高相电流 5.0A 且轮速为 0 -> 触发真实电流堵转锁存 */
    App_CanCmd_t c = {0};
    int latched_tick = -1;
    for (int i = 0; i < 120; i++) {
        if (i % 5 == 0) send_cmd(0.4f, 0.0f, seq++);
        feed_both_idle(0, 0, 5000, 5000, 35);
        c = App_Control(0);
        if (c.fault_cut) {
            latched_tick = i;
            break;
        }
    }
    assert(latched_tick >= (int)((STALL_STARTUP_BLANK_MS + STALL_DETECT_MS) / CONTROL_DT_MS) - 2);
    assert(c.fault_cut == 1 && c.iq_l_a == 0.0f && c.iq_r_a == 0.0f);
    assert((read_odom().status & PROTO_ST_STALL) != 0);

    /* 非零速指令下清故障必须被拒绝 */
    send_cmd(0.2f, 0.0f, seq++);
    send_sys(PROTO_SYS_CLEAR_FAULT, 0, PROTO_SYS_MAGIC, seq++);
    feed_both_idle(0, 0, 0, 0, 35);
    c = App_Control(0);
    assert(c.fault_cut == 1);

    /* 零速 + 正确 magic + CAN 在线 -> 解除堵转锁存 */
    send_cmd(0.0f, 0.0f, seq++);
    send_sys(PROTO_SYS_CLEAR_FAULT, 0, PROTO_SYS_MAGIC, seq++);
    feed_both_idle(0, 0, 0, 0, 35);
    c = App_Control(0);
    assert(c.fault_cut == 0 && (read_odom().status & PROTO_ST_STALL) == 0);
}

static void test_can_offline_busoff_and_overtemp(void) {
    /* 1) CAN 反馈超时离线 -> 锁存 CAN_FAULT */
    App_Init(0);
    feed_both_idle(0, 0, 0, 0, 30);
    App_Control(0);
    App_CanCmd_t c = {0};
    for (int i = 0; i < 15; i++) c = App_Control(0); /* 150ms 无反馈 > 100ms */
    assert(c.fault_cut == 1 && (read_odom().status & PROTO_ST_CAN_FAULT));

    /* CAN 恢复在线 + 零速 + 清故障 -> 恢复 */
    send_cmd(0.0f, 0.0f, 0);
    send_sys(PROTO_SYS_CLEAR_FAULT, 0, PROTO_SYS_MAGIC, 1);
    feed_both_idle(0, 0, 0, 0, 30);
    c = App_Control(0);
    assert(c.fault_cut == 0 && (read_odom().status & PROTO_ST_CAN_FAULT) == 0);

    /* 2) Bus-Off 立刻锁存切断转矩 */
    feed_both_idle(0, 0, 0, 0, 30);
    c = App_Control(1);
    assert(c.fault_cut == 1 && (read_odom().status & PROTO_ST_CAN_FAULT));

    /* 3) 电机过温 (>= 80C) 锁存 OVERTEMP, 降温前清故障无效 */
    App_Init(0);
    feed_both_idle(0, 0, 0, 0, 85);
    c = App_Control(0);
    assert(c.fault_cut == 1 && (read_odom().status & PROTO_ST_OVERTEMP));
    send_cmd(0.0f, 0.0f, 0);
    send_sys(PROTO_SYS_CLEAR_FAULT, 0, PROTO_SYS_MAGIC, 1);
    feed_both_idle(0, 0, 0, 0, 85);
    assert(App_Control(0).fault_cut == 1); /* 温度未降, 拒绝解除 */
    send_sys(PROTO_SYS_CLEAR_FAULT, 0, PROTO_SYS_MAGIC, 2);
    feed_both_idle(0, 0, 0, 0, 60);
    assert(App_Control(0).fault_cut == 0);
}

static void test_metrics_and_sys_cmds(void) {
    App_Init(PROTO_ST_IWDG_RESET);
    Proto_Metrics_t in = {
        .samples = 6000u,
        .period_max_err_us = 18u,
        .wcet_us = 42u,
        .uart_errors = 2u,
        .can_errors = 3u,
        .stack_min_ctrl = 190u,
        .stack_min_comm = 160u,
        .stack_min_mon = 120u,
        .flags = PROTO_METRIC_RTOS,
        .can_bus_off_cnt = 1u,
        .motor_temp_max_c = 0u,
        .reserved = 0u
    };
    App_SetRuntimeMetrics(&in);
    Proto_Metrics_t got = read_metrics();
    assert(got.samples == 6000u && got.period_max_err_us == 18u && got.wcet_us == 42u);
    assert(got.can_errors == 3u && got.can_bus_off_cnt == 1u && got.stack_min_ctrl == 190u);
    Proto_Odom_t o = read_odom();
    assert((o.status & PROTO_ST_IWDG_RESET) && (o.status & PROTO_ST_RTOS) && (o.status & PROTO_ST_UART_ERR));

    send_sys(PROTO_SYS_RESET_METRICS, 0, PROTO_SYS_MAGIC, 0);
    assert(App_TakeMetricsReset() == 1 && App_TakeMetricsReset() == 0);
    send_sys(PROTO_SYS_INJECT_HANG, 4, PROTO_SYS_MAGIC, 1);
    assert(App_TakeHangInject() == 0);
    send_sys(PROTO_SYS_INJECT_HANG, 2, PROTO_SYS_MAGIC, 2);
    assert(App_TakeHangInject() == 2 && App_TakeHangInject() == 0);
}

static void test_pid_derivative_on_measurement(void) {
    PID_Controller pid;
    PID_Init(&pid, 10.0f, 0.0f, 5.0f, 8.0f, 8.0f);
    float u = PID_Incremental_Calc(&pid, 0.5f, 0.0f);
    assert(fabsf(u - 5.0f) < 1e-4f);
    assert(PID_Incremental_Calc(&pid, NAN, 0.0f) == 0.0f);
}

int main(void) {
    test_basic_and_odom();
    test_real_current_stall_and_clear();
    test_can_offline_busoff_and_overtemp();
    test_metrics_and_sys_cmds();
    test_pid_derivative_on_measurement();
    assert(!locked);
    puts("app OK");
    return 0;
}
