#include "can_servo.h"
#include <string.h>

static int16_t clamp_raw(float v, int16_t lim) {
    if (v > (float)lim) return lim;
    if (v < -(float)lim) return (int16_t)(-lim);
    return (int16_t)v;
}

void CanServo_Reset(CanServo_State_t *st) {
    if (!st) return;
    memset(st, 0, sizeof *st);
}

void CanServo_PackCmd(uint8_t out[8], float iq_l_a, float iq_r_a,
                      float scale_raw_per_a, int16_t raw_limit) {
    int16_t raw_l = clamp_raw(iq_l_a * scale_raw_per_a, raw_limit);
    int16_t raw_r = clamp_raw(iq_r_a * scale_raw_per_a, raw_limit);
    out[0] = (uint8_t)((uint16_t)raw_l >> 8);
    out[1] = (uint8_t)((uint16_t)raw_l & 0xFFu);
    out[2] = (uint8_t)((uint16_t)raw_r >> 8);
    out[3] = (uint8_t)((uint16_t)raw_r & 0xFFu);
    out[4] = 0u;
    out[5] = 0u;
    out[6] = 0u;
    out[7] = 0u;
}

int CanServo_UnpackFb(const uint8_t in[8], size_t dlc, CanServo_RawFb_t *fb) {
    if (!in || !fb || dlc < 8u) return 0;
    uint16_t angle = (uint16_t)(((uint16_t)in[0] << 8) | in[1]);
    if (angle >= CAN_SERVO_ANGLE_MOD) return 0;
    fb->angle_raw = angle;
    fb->rpm       = (int16_t)(((uint16_t)in[2] << 8) | in[3]);
    fb->iq_raw    = (int16_t)(((uint16_t)in[4] << 8) | in[5]);
    fb->temp_c    = in[6];
    return 1;
}

int32_t CanServo_UpdateState(CanServo_State_t *st, const CanServo_RawFb_t *fb,
                             float amp_per_raw, int sign) {
    if (!st || !fb) return 0;
    int32_t delta = 0;
    if (st->inited) {
        int32_t diff = (int32_t)fb->angle_raw - (int32_t)st->last_angle;
        if (diff > (CAN_SERVO_ANGLE_MOD / 2))  diff -= CAN_SERVO_ANGLE_MOD;
        if (diff < -(CAN_SERVO_ANGLE_MOD / 2)) diff += CAN_SERVO_ANGLE_MOD;
        delta = diff * sign;
        st->total_ticks += delta;
    } else {
        st->inited = 1u;
    }
    st->last_angle = fb->angle_raw;
    st->rpm        = (int16_t)(fb->rpm * sign);
    st->iq_a       = (float)(fb->iq_raw * sign) * amp_per_raw;
    st->temp_c     = fb->temp_c;
    st->rx_count++;
    return delta;
}
