#include <assert.h>
#include <stdio.h>
#include "protocol.h"
int main(void) {
    Proto_Parser_t p = {0};
    uint8_t f[PROTO_MAX_FRAME];
    float in[5] = {0.3f, -1.0f, 2.0f, 3.0f, 0.5f}, out[5];
    size_t n = Proto_Pack(f, PROTO_TYPE_ODOM, in);
    assert(n == 26);
    /* 噪声 + 半帧 + 完整帧 */
    uint8_t junk[] = {0x00, 0x5A, 0x5A, 0xA5, 0x02, 0x11};
    int got = 0;
    for (size_t i = 0; i < sizeof junk; i++) got += Proto_Parse(&p, junk[i], out) != 0;
    for (int k = 0; k < 3; k++)
        for (size_t i = 0; i < n; i++) got += Proto_Parse(&p, f[i], out) == PROTO_TYPE_ODOM;
    assert(got >= 2 && out[0] == in[0] && out[4] == in[4]);
    /* 坏校验必须被拒绝 */
    Proto_Parser_t q = {0};
    n = Proto_Pack(f, PROTO_TYPE_CMD, in);
    f[4] ^= 1;
    for (size_t i = 0; i < n; i++) assert(Proto_Parse(&q, f[i], out) == 0);
    puts("protocol OK");
    return 0;
}
