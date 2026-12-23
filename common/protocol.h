/* 上下位机共用串口协议: 5A A5 type payload(小端float) checksum 0D 0A */
#ifndef PROTOCOL_H
#define PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_TYPE_CMD   0x01   /* payload: vx, wz            帧长 14 */
#define PROTO_TYPE_ODOM  0x02   /* payload: vx, wz, x, y, yaw 帧长 26 */
#define PROTO_MAX_FRAME  26

typedef struct {
    uint8_t buf[PROTO_MAX_FRAME];
    size_t  len;
} Proto_Parser_t;

/* 返回帧总长度; out 至少 PROTO_MAX_FRAME 字节; type 未知返回 0 */
size_t Proto_Pack(uint8_t *out, uint8_t type, const float *values);
/* 逐字节输入; 收到完整且校验正确的帧时返回 type 并写入 values, 否则返回 0 */
uint8_t Proto_Parse(Proto_Parser_t *p, uint8_t byte, float *values);

#ifdef __cplusplus
}
#endif
#endif
