#include "protocol.h"
#include <string.h>

uint16_t Proto_Crc16(const uint8_t *data, size_t n) {
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*data++) << 8;
        for (int i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

size_t Proto_Pack(uint8_t *out, uint8_t type, uint8_t seq, const void *payload, uint8_t len) {
    if (len > PROTO_MAX_PAYLOAD) return 0;
    out[0] = 0x5A; out[1] = 0xA5; out[2] = type; out[3] = seq; out[4] = len;
    memcpy(&out[5], payload, len);
    uint16_t crc = Proto_Crc16(&out[2], (size_t)len + 3);
    out[5 + len] = (uint8_t)crc;
    out[6 + len] = (uint8_t)(crc >> 8);
    return (size_t)len + 7;
}

/* 丢掉当前帧头, 保留缓冲区里可能的下一个帧头 */
static void resync(Proto_Parser_t *p) {
    size_t i = 1;
    while (i < p->len && p->buf[i] != 0x5A) i++;
    p->len -= i;
    memmove(p->buf, p->buf + i, p->len);
}

int Proto_Parse(Proto_Parser_t *p, uint8_t byte, Proto_Frame_t *frame) {
    if (p->len >= PROTO_MAX_FRAME) p->len = 0;          /* 防御性边界检查 */
    p->buf[p->len++] = byte;
    while (p->len > 0) {
        if (p->buf[0] != 0x5A || (p->len >= 2 && p->buf[1] != 0xA5)) { resync(p); continue; }
        if (p->len < 5) return 0;
        size_t n = p->buf[4];
        if (n > PROTO_MAX_PAYLOAD) { resync(p); continue; }
        if (p->len < n + 7) return 0;
        uint16_t crc = (uint16_t)(p->buf[5 + n] | (p->buf[6 + n] << 8));
        if (crc != Proto_Crc16(&p->buf[2], n + 3)) { p->crc_errors++; resync(p); continue; }
        frame->type = p->buf[2];
        frame->seq = p->buf[3];
        frame->len = (uint8_t)n;
        memcpy(frame->payload, &p->buf[5], n);
        p->len = 0;
        return 1;
    }
    return 0;
}
