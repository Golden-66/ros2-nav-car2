#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app.h"
#include "config.h"
static int locked;
void App_Lock(void) { assert(!locked); locked = 1; }
void App_Unlock(void) { assert(locked); locked = 0; }
static void send_cmd(float v, float w, uint8_t seq) {
    Proto_Cmd_t c = {v, w};
    uint8_t b[PROTO_MAX_FRAME];
    App_Rx(b, Proto_Pack(b, PROTO_TYPE_CMD, seq, &c, sizeof c));
}
static Proto_Odom_t odom(void) {
    uint8_t out[2 * PROTO_MAX_FRAME];
    size_t n = App_Telemetry(out);
    Proto_Parser_t p = {0};
    Proto_Frame_t f;
    Proto_Odom_t o = {0};
    for (size_t i = 0; i < n; i++)
        if (Proto_Parse(&p, out[i], &f) && f.type == PROTO_TYPE_ODOM) memcpy(&o, f.payload, sizeof o);
    return o;
}
int main(void) {
    App_Init(0);
    App_Motor_t m = App_Control(0, 0);
    assert(m.brake && !m.left);                          /* 上电无指令: 刹车 */
    send_cmd(0.3f, 0, 0);
    m = App_Control(0, 0);
    assert(!m.brake && m.left > 0 && m.left < 50);       /* 斜坡起步 */
    send_cmd(0.3f, 0, 3);
    assert(odom().rx_lost == 2);                         /* 序号 1、2 丢失 */
    for (int i = 0; i < 100; i++) m = App_Control(0, 0);
    assert(m.brake && (odom().status & PROTO_ST_CMD_TIMEOUT));
    App_Init(0);
    for (int i = 0; i < 100; i++) App_Control(10, 10);   /* 1000 脉冲 */
    float want = 1000.0f * 3.14159265f * WHEEL_DIAMETER_M / COUNTS_PER_REV;
    assert(fabsf(odom().x - want) < 1e-3f && fabsf(odom().y) < 1e-6f);
    puts("app OK");
    return 0;
}
