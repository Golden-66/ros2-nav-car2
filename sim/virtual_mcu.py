"""把固件的 App/、protocol.c、can_servo.c 编译成动态库, 接双路虚拟 CAN 伺服电调 (0x201/0x202) 和虚拟串口。
单独运行: python3 sim/virtual_mcu.py  (串口为 /tmp/car, 供 scripts/step_test.py / bench_metrics.py 使用)"""
import ctypes, math, os, pty, struct, subprocess, time, tty

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DT = 0.01
WHEEL_DIAMETER_M = 0.065
GEAR_RATIO = 36.0
TICKS_PER_WHEEL_REV = 8192.0 * GEAR_RATIO
M_PER_TICK = math.pi * WHEEL_DIAMETER_M / TICKS_PER_WHEEL_REV
LEFT_SIGN, RIGHT_SIGN = 1, -1


class AppCanCmd(ctypes.Structure):
    _fields_ = [
        ('std_id', ctypes.c_uint32),
        ('dlc', ctypes.c_uint8),
        ('data', ctypes.c_uint8 * 8),
        ('iq_l_a', ctypes.c_float),
        ('iq_r_a', ctypes.c_float),
        ('fault_cut', ctypes.c_uint8),
    ]


def load_firmware():
    so = '/tmp/libvmcu.so'
    src = [
        f'{ROOT}/sim/vmcu_port.c',
        f'{ROOT}/common/protocol.c',
        f'{ROOT}/common/can_servo.c',
        f'{ROOT}/firmware_stm32/App/app.c',
        f'{ROOT}/firmware_stm32/App/pid.c',
    ]
    subprocess.check_call([
        os.environ.get('HOSTCC', 'gcc'), '-shared', '-fPIC', '-O2',
        f'-I{ROOT}/common', f'-I{ROOT}/firmware_stm32/App', *src, '-lm', '-o', so,
    ])
    fw = ctypes.CDLL(so)
    fw.App_Control.restype = AppCanCmd
    fw.App_Control.argtypes = [ctypes.c_uint8]
    fw.App_Rx.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
    fw.App_CanRx.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_size_t]
    fw.App_Telemetry.restype = ctypes.c_size_t
    fw.App_TelemetryMetrics.restype = ctypes.c_size_t
    fw.App_Init(0)
    return fw


class _VirtualCanServo:
    """模拟单路 C610/C620 CAN FOC 伺服: 内环电流滞后 + 机械惯量/阻尼 + 13-bit 编码器。"""

    def __init__(self, std_id, sign):
        self.std_id = std_id
        self.sign = sign
        self.speed = 0.0          # 车轮线速度 m/s (已按车体前向为正)
        self.iq_a = 0.0           # 真实相电流 A (车体前向正)
        self.ticks_f = 0.0        # 连续转子刻度 (电机轴向)
        self.temp_c = 32
        self.stalled = False
        self.offline = False

    def step(self, iq_cmd_raw, dt=0.001):
        # 还原车体方向上的目标相电流 (A)
        iq_cmd_a = (iq_cmd_raw * 0.001) * self.sign
        # 20kHz 电流内环在 10ms 步长下近乎瞬时跟踪 (一阶 tau=0.002s 近似)
        self.iq_a += (iq_cmd_a - self.iq_a) * 0.39
        if self.stalled:
            self.speed = 0.0
        else:
            # 简化力矩-阻尼动力学: 1A 约产生 0.9 m/s^2 加速度, 粘滞阻尼 2.2/s
            acc = 0.9 * self.iq_a - 2.2 * self.speed
            self.speed += acc * dt
            if abs(self.iq_a) < 0.05 and abs(self.speed) < 0.005:
                self.speed = 0.0

        # 车轮线速度 -> 电机轴 13-bit 转子角 (0..8191) 与 rpm
        dticks_motor = (self.speed * dt / M_PER_TICK) * self.sign
        self.ticks_f += dticks_motor
        angle = int(round(self.ticks_f)) % 8192
        rotor_rps = (self.speed / (math.pi * WHEEL_DIAMETER_M)) * GEAR_RATIO * self.sign
        rpm = max(-32767, min(32767, int(round(rotor_rps * 60.0))))
        iq_raw = max(-32767, min(32767, int(round(self.iq_a * self.sign * 1000.0))))
        frame = struct.pack('>HhhBB', angle, rpm, iq_raw, int(self.temp_c), 0)
        return frame


class VirtualMcu:
    """将编译后的真实固件控制核接入双路虚拟 CAN 伺服 (0x201/0x202) 与 PTY /tmp/car。"""

    def __init__(self, link='/tmp/car'):
        self.fw = load_firmware()
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.slave = slave
        if os.path.lexists(link):
            os.remove(link)
        os.symlink(os.ttyname(slave), link)
        os.set_blocking(self.master, False)

        self.left_servo = _VirtualCanServo(0x201, LEFT_SIGN)
        self.right_servo = _VirtualCanServo(0x202, RIGHT_SIGN)
        self.bus_off = False
        self.ticks = 0
        self.tx = ctypes.create_string_buffer(160)
        self.sl = self.sr = 0.0
        # 喂入首帧初始反馈, 让伺服进入在线态
        self._push_can_fb(0, 0)

    def set_stall(self, left=False, right=False):
        self.left_servo.stalled = bool(left)
        self.right_servo.stalled = bool(right)

    def set_can_offline(self, left=False, right=False):
        self.left_servo.offline = bool(left)
        self.right_servo.offline = bool(right)

    def set_bus_off(self, bus_off=False):
        self.bus_off = bool(bus_off)

    def set_temp(self, temp_c):
        self.left_servo.temp_c = int(temp_c)
        self.right_servo.temp_c = int(temp_c)

    def _push_can_fb(self, raw_l, raw_r):
        for _ in range(10):               # C610 按 1kHz 回传, 一个控制周期 10 帧
            fb_l = self.left_servo.step(raw_l)
            fb_r = self.right_servo.step(raw_r)
            if not self.bus_off:
                if not self.left_servo.offline:
                    self.fw.App_CanRx(0x201, fb_l, 8)
                if not self.right_servo.offline:
                    self.fw.App_CanRx(0x202, fb_r, 8)
        self.sl = self.left_servo.speed
        self.sr = self.right_servo.speed

    def step(self):
        """运行一个 10ms 控制周期 (串口收包 -> 真实固件控制 -> 0x200 CAN 下发 -> 伺服回传 0x201/0x202)。"""
        try:
            data = os.read(self.master, 4096)
            self.fw.App_Rx(data, len(data))
        except BlockingIOError:
            pass

        out = self.fw.App_Control(1 if self.bus_off else 0)
        cmd_bytes = bytes(out.data)
        raw_l, raw_r = struct.unpack('>hh', cmd_bytes[:4])
        if self.bus_off:
            raw_l = raw_r = 0
        self._push_can_fb(raw_l, raw_r)

        self.ticks += 1
        if self.ticks % 2 == 0:
            n = self.fw.App_Telemetry(self.tx)
            if self.ticks % 50 == 0:
                m_buf = ctypes.create_string_buffer(64)
                mn = self.fw.App_TelemetryMetrics(m_buf)
                payload = self.tx.raw[:n] + m_buf.raw[:mn]
            else:
                payload = self.tx.raw[:n]
            try:
                os.write(self.master, payload)
            except BlockingIOError:
                pass
        return self.sl, self.sr


if __name__ == '__main__':
    mcu = VirtualMcu()
    print('虚拟单片机 (bxCAN 双伺服 SIL) 已启动: /tmp/car', flush=True)
    nxt = time.time()
    while True:
        mcu.step()
        nxt += DT
        time.sleep(max(0.0, nxt - time.time()))
