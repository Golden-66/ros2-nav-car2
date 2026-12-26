/* 帧: 5A A5 | type | seq | len | payload[len] | CRC16(小端)
 * CRC16-CCITT-FALSE, 覆盖 type..payload; 多字节数据均为小端。 */
#ifndef PROTOCOL_H
#define PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_TYPE_CMD    0x01   /* Proto_Cmd_t   上位机 -> 下位机 */
#define PROTO_TYPE_ODOM   0x02   /* Proto_Odom_t  下位机 -> 上位机 */
#define PROTO_TYPE_DEBUG  0x03   /* Proto_Debug_t 下位机 -> 上位机 */
#define PROTO_TYPE_PID    0x04   /* Proto_Pid_t   上位机 -> 下位机 */
#define PROTO_MAX_PAYLOAD 32
#define PROTO_MAX_FRAME   (PROTO_MAX_PAYLOAD + 7)

#define PROTO_ST_CMD_TIMEOUT 0x01
#define PROTO_ST_HSE_FAILED  0x02
#define PROTO_ST_IWDG_RESET  0x04

typedef struct { float vx, wz; } Proto_Cmd_t;
typedef struct { float vx, wz, x, y, yaw; uint16_t rx_lost, status; } Proto_Odom_t;
typedef struct { float target_l, meas_l, target_r, meas_r, pwm_l, pwm_r; } Proto_Debug_t;
typedef struct { float kp, ki, kd; } Proto_Pid_t;

typedef struct {
    uint8_t type, seq, len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} Proto_Frame_t;

typedef struct {
    uint8_t  buf[PROTO_MAX_FRAME];
    size_t   len;
    uint32_t crc_errors;
} Proto_Parser_t;

uint16_t Proto_Crc16(const uint8_t *data, size_t n);
/* out 至少 PROTO_MAX_FRAME 字节; 返回帧长, payload 过长返回 0 */
size_t Proto_Pack(uint8_t *out, uint8_t type, uint8_t seq, const void *payload, uint8_t len);
/* 逐字节输入; 得到一帧完整且 CRC 正确的数据时返回 1 */
int Proto_Parse(Proto_Parser_t *p, uint8_t byte, Proto_Frame_t *frame);

#ifdef __cplusplus
}
#endif
#endif
