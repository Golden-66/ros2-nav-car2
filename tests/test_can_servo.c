#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "can_servo.h"

static void pack_fb(uint8_t out[8], uint16_t angle, int16_t rpm, int16_t iq_raw, uint8_t temp) {
    out[0] = (uint8_t)(angle >> 8);
    out[1] = (uint8_t)(angle & 0xFFu);
    out[2] = (uint8_t)((uint16_t)rpm >> 8);
    out[3] = (uint8_t)((uint16_t)rpm & 0xFFu);
    out[4] = (uint8_t)((uint16_t)iq_raw >> 8);
    out[5] = (uint8_t)((uint16_t)iq_raw & 0xFFu);
    out[6] = temp;
    out[7] = 0u;
}

int main(void) {
    /* 1) 下行 0x200 大端打包与限幅 */
    uint8_t cmd[8];
    CanServo_PackCmd(cmd, 3.5f, -15.0f, 1000.0f, 10000);
    int16_t raw_l = (int16_t)(((uint16_t)cmd[0] << 8) | cmd[1]);
    int16_t raw_r = (int16_t)(((uint16_t)cmd[2] << 8) | cmd[3]);
    assert(raw_l == 3500 && raw_r == -10000);
    assert(cmd[4] == 0 && cmd[5] == 0 && cmd[6] == 0 && cmd[7] == 0);

    /* 2) 上行 0x201/0x202 解包与边界拒收 */
    uint8_t raw[8];
    CanServo_RawFb_t fb;
    pack_fb(raw, 8192u, 100, 500, 40u); /* angle 超出 0..8191 */
    assert(CanServo_UnpackFb(raw, 8u, &fb) == 0);
    pack_fb(raw, 8000u, 1200, -4500, 48u);
    assert(CanServo_UnpackFb(raw, 7u, &fb) == 0); /* DLC < 8 拒收 */
    assert(CanServo_UnpackFb(raw, 8u, &fb) == 1);
    assert(fb.angle_raw == 8000u && fb.rpm == 1200 && fb.iq_raw == -4500 && fb.temp_c == 48u);

    /* 3) 13-bit 多圈正反向跨零展开与安装符号修正 */
    CanServo_State_t st;
    CanServo_Reset(&st);
    pack_fb(raw, 8100u, 500, 2000, 35u);
    assert(CanServo_UnpackFb(raw, 8u, &fb));
    assert(CanServo_UpdateState(&st, &fb, 0.001f, 1) == 0); /* 首帧仅对齐起点 */

    /* 正向跨越 8191 -> 100: 实际增量 +192 */
    pack_fb(raw, 100u, 500, 2500, 36u);
    assert(CanServo_UnpackFb(raw, 8u, &fb));
    assert(CanServo_UpdateState(&st, &fb, 0.001f, 1) == 192);
    assert(st.total_ticks == 192 && fabsf(st.iq_a - 2.5f) < 1e-4f && st.temp_c == 36u);

    /* 反向跨越 100 -> 8100: 实际增量 -192 */
    pack_fb(raw, 8100u, -500, -1500, 37u);
    assert(CanServo_UnpackFb(raw, 8u, &fb));
    assert(CanServo_UpdateState(&st, &fb, 0.001f, 1) == -192);
    assert(st.total_ticks == 0 && fabsf(st.iq_a + 1.5f) < 1e-4f);

    /* 右轮镜像安装 sign = -1 */
    CanServo_Reset(&st);
    pack_fb(raw, 100u, -300, -3000, 42u);
    CanServo_UnpackFb(raw, 8u, &fb);
    CanServo_UpdateState(&st, &fb, 0.001f, -1);
    pack_fb(raw, 8100u, -300, -3000, 42u);
    CanServo_UnpackFb(raw, 8u, &fb);
    assert(CanServo_UpdateState(&st, &fb, 0.001f, -1) == 192);
    assert(fabsf(st.iq_a - 3.0f) < 1e-4f && st.rpm == 300);

    puts("can_servo OK");
    return 0;
}
