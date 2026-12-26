#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "protocol.h"

static int feed(Proto_Parser_t *p, const uint8_t *d, size_t n, Proto_Frame_t *f) {
    int got = 0;
    for (size_t i = 0; i < n; i++) got += Proto_Parse(p, d[i], f);
    return got;
}

int main(void) {
    assert(Proto_Crc16((const uint8_t *)"123456789", 9) == 0x29B1);

    /* 超长 payload 拒绝 */
    uint8_t big[PROTO_MAX_PAYLOAD + 1] = {0};
    uint8_t b[PROTO_MAX_FRAME];
    assert(Proto_Pack(b, PROTO_TYPE_CMD, 0, big, PROTO_MAX_PAYLOAD + 1) == 0);

    Proto_Parser_t p = {0};
    Proto_Frame_t f;
    Proto_Cmd_t c = {0.3f, -1.0f};
    size_t n = Proto_Pack(b, PROTO_TYPE_CMD, 7, &c, sizeof c);
    assert(n == 15);

    /* 假帧头嵌套 + 粘包 + 完整帧 */
    uint8_t junk[] = {0x00, 0x5A, 0x5A, 0xA5, 0x01, 0x11};
    int got = feed(&p, junk, sizeof junk, &f);
    for (int k = 0; k < 4; k++) got += feed(&p, b, n, &f);
    assert(got >= 2 && f.seq == 7 && !memcmp(f.payload, &c, sizeof c));

    /* METRICS 与 SYS 帧往返验证 */
    Proto_Metrics_t mt = {1000u, 15u, 33u, 1u, 180u, 150u, 110u, PROTO_METRIC_RTOS, 0u};
    n = Proto_Pack(b, PROTO_TYPE_METRICS, 42, &mt, sizeof mt);
    assert(n == 31);
    assert(feed(&p, b, n, &f) == 1 && f.type == PROTO_TYPE_METRICS && f.seq == 42);
    assert(memcmp(f.payload, &mt, sizeof mt) == 0);

    Proto_SysCmd_t sc = {PROTO_SYS_CLEAR_FAULT, 0u, PROTO_SYS_MAGIC};
    n = Proto_Pack(b, PROTO_TYPE_SYS, 43, &sc, sizeof sc);
    assert(n == 11);
    assert(feed(&p, b, n, &f) == 1 && f.type == PROTO_TYPE_SYS && f.seq == 43);
    assert(memcmp(f.payload, &sc, sizeof sc) == 0);

    /* 坏 CRC 拒绝 */
    Proto_Parser_t q = {0};
    n = Proto_Pack(b, PROTO_TYPE_CMD, 7, &c, sizeof c);
    b[6] ^= 1;
    assert(feed(&q, b, n, &f) == 0 && q.crc_errors == 1);

    /* 2000 万字节随机/伪帧头模糊测试 */
    Proto_Parser_t r = {0};
    srand(1);
    for (long i = 0; i < 20000000; i++) {
        const uint8_t k[] = {0x5A, 0xA5, 0x01, 0x08, 0x20, 0x00};
        Proto_Parse(&r, (rand() & 1) ? k[rand() % 6] : (uint8_t)rand(), &f);
        assert(r.len < PROTO_MAX_FRAME);
    }
    puts("protocol OK");
    return 0;
}
