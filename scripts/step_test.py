#!/usr/bin/env python3
"""PID 阶跃响应记录(台架时车轮架空)。需要 pip install pyserial matplotlib。
例: python3 step_test.py --port COM5 --speed 0.3 --kp 400 --ki 30 --out run1
运行时不要同时启动 base_driver。"""
import argparse, binascii, csv, struct, time
import serial

ap = argparse.ArgumentParser()
ap.add_argument('--port', default='/tmp/car')
ap.add_argument('--speed', type=float, default=0.3)
ap.add_argument('--seconds', type=float, default=3.0)
ap.add_argument('--kp', type=float)
ap.add_argument('--ki', type=float)
ap.add_argument('--kd', type=float, default=0.0)
ap.add_argument('--out', default='step')
a = ap.parse_args()

ser = serial.Serial(a.port, 115200, timeout=0.005)
seq = 0

def send(kind, payload):
    global seq
    body = struct.pack('<3B', kind, seq, len(payload)) + payload
    ser.write(b'\x5a\xa5' + body + struct.pack('<H', binascii.crc_hqx(body, 0xFFFF)))
    seq = (seq + 1) & 255

buf, rows = b'', []

def receive(t):
    global buf
    buf += ser.read(256)
    while True:
        i = buf.find(b'\x5a\xa5')
        if i < 0:
            buf = buf[-1:]
            return
        buf = buf[i:]
        if len(buf) < 5 or len(buf) < buf[4] + 7:
            return
        n = buf[4]
        if n <= 32 and binascii.crc_hqx(buf[2:5 + n], 0xFFFF) == struct.unpack_from('<H', buf, 5 + n)[0]:
            if buf[2] == 3 and n == 24:
                rows.append((round(t, 3), *struct.unpack_from('<6f', buf, 5)))
            buf = buf[n + 7:]
        else:
            buf = buf[2:]

if (a.kp is None) != (a.ki is None):
    ap.error('--kp 和 --ki 需要同时给出')
if a.kp is not None:
    send(4, struct.pack('<3f', a.kp, a.ki, a.kd))
time.sleep(0.2)
ser.reset_input_buffer()
t0 = next_cmd = time.time()
try:
    while time.time() - t0 < a.seconds:
        if time.time() >= next_cmd:
            send(1, struct.pack('<2f', a.speed, 0.0))
            next_cmd += 0.05
        receive(time.time() - t0)
finally:
    send(1, struct.pack('<2f', 0.0, 0.0))

if not rows:
    raise SystemExit('没有收到调试帧, 检查串口和固件')
with open(a.out + '.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['t', 'target_l', 'meas_l', 'target_r', 'meas_r', 'pwm_l', 'pwm_r'])
    w.writerows(rows)

for name, col in (('左轮', 2), ('右轮', 4)):
    y = [r[col] for r in rows]
    t = [r[0] for r in rows]
    t10 = next((t[i] for i, v in enumerate(y) if v >= 0.1 * a.speed), None)
    t90 = next((t[i] for i, v in enumerate(y) if v >= 0.9 * a.speed), None)
    tail = y[-max(1, len(y) // 4):]
    rise = f'{t90 - t10:.2f}s' if t90 is not None else '未达到'
    print(f'{name}: 上升时间 {rise}, 超调 {max(0, max(y) / a.speed - 1) * 100:.1f}%, '
          f'稳态误差 {a.speed - sum(tail) / len(tail):+.3f} m/s')

try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.plot([r[0] for r in rows], [r[1] for r in rows], 'k--', label='target')
    plt.plot([r[0] for r in rows], [r[2] for r in rows], label='left')
    plt.plot([r[0] for r in rows], [r[4] for r in rows], label='right')
    plt.xlabel('time (s)'); plt.ylabel('speed (m/s)'); plt.legend(); plt.grid()
    plt.title(f'port={a.port} kp={a.kp} ki={a.ki}')
    plt.savefig(a.out + '.png', dpi=120)
except ImportError:
    print('未安装 matplotlib, 只保存了 CSV')
