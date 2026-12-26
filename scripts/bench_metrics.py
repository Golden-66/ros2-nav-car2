#!/usr/bin/env python3
"""台架验收与对比工具 (裸机 DWT 基线 vs FreeRTOS 实测 / 逐任务卡死看门狗测试 / 清除堵转锁存)。
用法示例:
  1) 采集裸机或 FreeRTOS DWT 时序 + 栈水位 (带 20Hz 串口指令负载, 持续 60s):
     python3 scripts/bench_metrics.py --port COM5 --mode monitor --seconds 60 --cmd-hz 20
  2) 逐任务人为卡死验证位图 IWDG 复位 (1=Control, 2=Comm, 3=Monitor):
     python3 scripts/bench_metrics.py --port COM5 --mode hang-test --task 1
  3) 解除堵转锁存 (先发零速再发清故障):
     python3 scripts/bench_metrics.py --port COM5 --mode clear-fault
"""
import argparse, binascii, struct, time
import serial

PROTO_CMD, PROTO_ODOM, PROTO_METRICS, PROTO_SYS = 1, 2, 5, 6
SYS_MAGIC = 0xA55A
SYS_CLEAR_FAULT, SYS_RESET_METRICS, SYS_INJECT_HANG = 1, 2, 3

ST_BITS = [
    (0x01, 'CMD_TIMEOUT'), (0x02, 'HSE_FAILED'), (0x04, 'IWDG_RESET'),
    (0x08, 'STALL'), (0x10, 'RTOS'), (0x20, 'UART_ERR'),
]


def pack(kind, seq, payload):
    body = struct.pack('<3B', kind, seq & 0xFF, len(payload)) + payload
    return b'\x5a\xa5' + body + struct.pack('<H', binascii.crc_hqx(body, 0xFFFF))


def fmt_status(st):
    names = [name for bit, name in ST_BITS if st & bit]
    return f'0x{st:02x} (' + (','.join(names) if names else 'OK') + ')'


def parse_stream(buf):
    frames = []
    while True:
        i = buf.find(b'\x5a\xa5')
        if i < 0:
            return buf[-1:], frames
        buf = buf[i:]
        if len(buf) < 5 or len(buf) < buf[4] + 7:
            return buf, frames
        n = buf[4]
        if n <= 32 and binascii.crc_hqx(buf[2:5 + n], 0xFFFF) == struct.unpack_from('<H', buf, 5 + n)[0]:
            frames.append((buf[2], buf[3], buf[5:5 + n]))
            buf = buf[n + 7:]
        else:
            buf = buf[2:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/tmp/car')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--mode', choices=['monitor', 'hang-test', 'clear-fault'], default='monitor')
    ap.add_argument('--seconds', type=float, default=30.0)
    ap.add_argument('--cmd-hz', type=float, default=20.0, help='monitor 模式下的串口指令发送频率 (0=不发)')
    ap.add_argument('--task', type=int, choices=[1, 2, 3], default=1, help='hang-test 目标: 1=Control, 2=Comm, 3=Monitor')
    a = ap.parse_args()

    ser = serial.Serial(a.port, a.baud, timeout=0.01)
    seq = 0

    def send(kind, payload):
        nonlocal seq
        ser.write(pack(kind, seq, payload))
        seq = (seq + 1) & 0xFF

    if a.mode == 'clear-fault':
        send(PROTO_CMD, struct.pack('<2f', 0.0, 0.0))
        time.sleep(0.05)
        send(PROTO_SYS, struct.pack('<BBH', SYS_CLEAR_FAULT, 0, SYS_MAGIC))
        print('已发送零速 + 清除堵转故障指令')
        return

    if a.mode == 'hang-test':
        print(f'注入任务 {a.task} 卡死 (1=Control, 2=Comm, 3=Monitor), 观察看门狗复位...')
        send(PROTO_SYS, struct.pack('<BBH', SYS_INJECT_HANG, a.task, SYS_MAGIC))
        buf, t0 = b'', time.time()
        saw_gap = False
        last_rx = t0
        while time.time() - t0 < 5.0:
            chunk = ser.read(256)
            now = time.time()
            if chunk:
                if now - last_rx > 0.15:
                    saw_gap = True
                last_rx = now
                buf, frames = parse_stream(buf + chunk)
                for kind, _s, pl in frames:
                    if kind == PROTO_ODOM and len(pl) == 24:
                        _, _, _, _, _, rx_lost, st = struct.unpack('<5fHH', pl)
                        if st & 0x04:
                            print(f'复位确认! 耗时 {now - t0:.2f}s (中断停顿={saw_gap}), status={fmt_status(st)}, rx_lost={rx_lost}')
                            return
        raise SystemExit('5 秒内未观察到 IWDG_RESET 标志, 检查固件与串口连接')

    # monitor 模式: 重置 DWT 统计 -> 施加指定串口负载 -> 汇总基线/对比数据
    send(PROTO_SYS, struct.pack('<BBH', SYS_RESET_METRICS, 0, SYS_MAGIC))
    time.sleep(0.1)
    ser.reset_input_buffer()

    buf = b''
    t0 = time.time()
    next_cmd = t0
    last_odom = None
    last_metrics = None
    tx_count = 0
    while time.time() - t0 < a.seconds:
        now = time.time()
        if a.cmd_hz > 0 and now >= next_cmd:
            send(PROTO_CMD, struct.pack('<2f', 0.0, 0.0))  # 零速负载帧, 不动电机即可压测串口
            tx_count += 1
            next_cmd += 1.0 / a.cmd_hz
        buf, frames = parse_stream(buf + ser.read(256))
        for kind, _s, pl in frames:
            if kind == PROTO_ODOM and len(pl) == 24:
                last_odom = struct.unpack('<5fHH', pl)
            elif kind == PROTO_METRICS and len(pl) == 24:
                last_metrics = struct.unpack('<3I6H', pl)

    if not last_metrics:
        raise SystemExit('未收到 PROTO_TYPE_METRICS (0x05) 帧, 请确认固件版本与串口连接')

    samples, max_err_us, wcet_us, uerr, s_ctrl, s_comm, s_mon, flags, _ = last_metrics
    mode_str = 'FreeRTOS (全静态)' if (flags & 1) else '裸机基线'
    print('================ 时序与资源验收报告 ================')
    print(f'运行模式:           {mode_str}')
    print(f'测试时长 / 负载:    {a.seconds:.1f}s (实收 {samples} 拍 ≈ {samples * 0.01:.1f}s), 串口 {a.baud} bps, 下行负载 {a.cmd_hz:.1f} Hz ({tx_count} 帧)')
    print(f'10ms 周期最大偏差:  {max_err_us} us')
    print(f'控制最大执行时间:   {wcet_us} us (WCET)')
    print(f'串口硬件错误计数:   {uerr}')
    if flags & 1:
        print(f'任务栈最低剩余:     Control={s_ctrl}w ({s_ctrl*4}B), Comm={s_comm}w ({s_comm*4}B), Monitor={s_mon}w ({s_mon*4}B)')
    if last_odom:
        print(f'下位机状态 / 丢帧:  status={fmt_status(last_odom[6])}, mcu_rx_lost={last_odom[5]}')


if __name__ == '__main__':
    main()
