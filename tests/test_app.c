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
    App_Motor_t m = App_Control(0, 0);
    assert(m.brake && !m.left && !m.disable);              /* 上电无指令: 刹车 */

    send_cmd(0.3f, 0.0f, 0);
    m = App_Control(0, 0);
    assert(!m.brake && !m.disable && m.left > 0 && m.left < 50); /* 斜坡起步 */

    send_cmd(0.3f, 0.0f, 3);
    assert(read_odom().rx_lost == 2);                      /* 序号 1、2 丢失 */

    for (int i = 0; i < 100; i++) m = App_Control(0, 0);
    assert(m.brake && !m.disable && (read_odom().status & PROTO_ST_CMD_TIMEOUT));

    App_Init(0);
    for (int i = 0; i < 100; i++) App_Control(10, 10);     /* 1000 脉冲 */
    float want = 1000.0f * 3.14159265f * WHEEL_DIAMETER_M / COUNTS_PER_REV;
    Proto_Odom_t o = read_odom();
    assert(fabsf(o.x - want) < 1e-3f && fabsf(o.y) < 1e-6f);
}

static void test_stall_latch_and_clear(void) {
    App_Init(0);
    uint8_t seq = 0;
    App_Motor_t m = {0};

    /* 持续给满速指令但编码器保持 0 脉冲 (模拟物理堵转) */
    int latched_tick = -1;
    for (int i = 0; i < 200; i++) {
        if (i % 5 == 0) send_cmd(0.6f, 0.0f, seq++);
        m = App_Control(0, 0);
        if (m.disable) {
            latched_tick = i;
            break;
        }
    }
    /* 起步屏蔽(200ms) + 斜坡爬升至 PWM>=600 + 连续 500ms 后必须触发堵转锁存 */
    assert(latched_tick >= (STALL_STARTUP_BLANK_MS + STALL_DETECT_MS) / CONTROL_DT_MS);
    assert(m.disable == 1 && m.left == 0 && m.right == 0);
    assert((read_odom().status & PROTO_ST_STALL) != 0);

    /* 目标速度非零时发送清故障命令必须被拒绝 (防止突然窜车) */
    send_cmd(0.3f, 0.0f, seq++);
    send_sys(PROTO_SYS_CLEAR_FAULT, 0, PROTO_SYS_MAGIC, seq++);
    m = App_Control(0, 0);
    assert(m.disable == 1 && (read_odom().status & PROTO_ST_STALL) != 0);

    /* 错误 magic 必须被忽略 */
    send_cmd(0.0f, 0.0f, seq++);
    send_sys(PROTO_SYS_CLEAR_FAULT, 0, 0x1234u, seq++);
    m = App_Control(0, 0);
    assert(m.disable == 1);

    /* 目标速度为 0 且 magic 正确时才解除锁存并回到刹车态 */
    send_cmd(0.0f, 0.0f, seq++);
    send_sys(PROTO_SYS_CLEAR_FAULT, 0, PROTO_SYS_MAGIC, seq++);
    m = App_Control(0, 0);
    assert(m.disable == 0 && m.brake == 1);
    assert((read_odom().status & PROTO_ST_STALL) == 0);
}

static void test_metrics_and_sys_cmds(void) {
    App_Init(PROTO_ST_IWDG_RESET);
    Proto_Metrics_t in = {
        .samples = 6000u,
        .period_max_err_us = 18u,
        .wcet_us = 42u,
        .uart_errors = 2u,
        .stack_min_ctrl = 190u,
        .stack_min_comm = 160u,
        .stack_min_mon = 120u,
        .flags = PROTO_METRIC_RTOS,
        .reserved = 0u
    };
    App_SetRuntimeMetrics(&in);
    Proto_Metrics_t got = read_metrics();
    assert(got.samples == 6000u && got.period_max_err_us == 18u && got.wcet_us == 42u);
    assert(got.stack_min_ctrl == 190u && got.uart_errors == 2u);
    Proto_Odom_t o = read_odom();
    assert((o.status & PROTO_ST_IWDG_RESET) && (o.status & PROTO_ST_RTOS) && (o.status & PROTO_ST_UART_ERR));

    send_sys(PROTO_SYS_RESET_METRICS, 0, PROTO_SYS_MAGIC, 0);
    assert(App_TakeMetricsReset() == 1);
    assert(App_TakeMetricsReset() == 0);

    send_sys(PROTO_SYS_INJECT_HANG, 4, PROTO_SYS_MAGIC, 1); /* 越界任务号必须拒绝 */
    assert(App_TakeHangInject() == 0);
    send_sys(PROTO_SYS_INJECT_HANG, 2, PROTO_SYS_MAGIC, 2);
    assert(App_TakeHangInject() == 2);
    assert(App_TakeHangInject() == 0);
}

static void test_pid_derivative_on_measurement(void) {
    PID_Controller pid;
    PID_Init(&pid, 100.0f, 0.0f, 50.0f, 300.0f, 1000.0f);
    /* 目标阶跃 0 -> 1.0, 测量值仍为 0: 微分先行下 D 项为 0, 输出仅含 P 项 100.0 */
    float u = PID_Incremental_Calc(&pid, 1.0f, 0.0f);
    assert(fabsf(u - 100.0f) < 1e-4f);
    /* NaN 防护 */
    assert(PID_Incremental_Calc(&pid, NAN, 0.0f) == 0.0f);
}

int main(void) {
    test_basic_and_odom();
    test_stall_latch_and_clear();
    test_metrics_and_sys_cmds();
    test_pid_derivative_on_measurement();
    assert(!locked);
    puts("app OK");
    return 0;
}
