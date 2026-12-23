#include "protocol.h"
#include <string.h>

static size_t float_count(uint8_t type) {
    if (type == PROTO_TYPE_CMD) return 2;
    if (type == PROTO_TYPE_ODOM) return 5;
    return 0;
}

static uint8_t checksum(const uint8_t *p, size_t n) {
    uint8_t s = 0;
    while (n--) s += *p++;
    return s;
}

size_t Proto_Pack(uint8_t *out, uint8_t type, const float *values) {
    size_t n = float_count(type) * 4;
    if (n == 0) return 0;
    out[0] = 0x5A; out[1] = 0xA5; out[2] = type;
    memcpy(&out[3], values, n);
    out[3 + n] = checksum(out, 3 + n);
    out[4 + n] = 0x0D; out[5 + n] = 0x0A;
    return n + 6;
}

/* 丢掉开头的无效字节, 保留可能的下一帧帧头 */
static void resync(Proto_Parser_t *p) {
    size_t i = 1;
    while (i < p->len && p->buf[i] != 0x5A) i++;
    p->len -= i;
    memmove(p->buf, p->buf + i, p->len);
}

uint8_t Proto_Parse(Proto_Parser_t *p, uint8_t byte, float *values) {
    p->buf[p->len++] = byte;
    while (p->len > 0) {
        if (p->buf[0] != 0x5A) { resync(p); continue; }
        if (p->len >= 2 && p->buf[1] != 0xA5) { resync(p); continue; }
        if (p->len < 3) return 0;
        size_t n = float_count(p->buf[2]) * 4;
        if (n == 0) { resync(p); continue; }
        if (p->len < n + 6) return 0;
        if (p->buf[3 + n] == checksum(p->buf, 3 + n) &&
            p->buf[4 + n] == 0x0D && p->buf[5 + n] == 0x0A) {
            uint8_t type = p->buf[2];
            memcpy(values, &p->buf[3], n);
            p->len = 0;
            return type;
        }
        resync(p);
    }
    return 0;
}
