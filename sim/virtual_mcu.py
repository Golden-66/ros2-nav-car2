"""把固件的 App/ 和协议代码编译成动态库, 接一个电机模型和虚拟串口。
单独运行: python3 sim/virtual_mcu.py  (串口为 /tmp/car, 供 scripts/step_test.py 使用)"""
import ctypes, math, os, pty, subprocess, time, tty

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DT = 0.01
M_PER_COUNT = math.pi * 0.065 / 1560.0


class Motor(ctypes.Structure):
    _fields_ = [('left', ctypes.c_int16), ('right', ctypes.c_int16), ('brake', ctypes.c_uint8)]


def load_firmware():
    so = '/tmp/libvmcu.so'
    src = [f'{ROOT}/sim/vmcu_port.c', f'{ROOT}/common/protocol.c',
           f'{ROOT}/firmware_stm32/App/app.c', f'{ROOT}/firmware_stm32/App/pid.c']
    subprocess.check_call([os.environ.get('HOSTCC', 'gcc'), '-shared', '-fPIC', '-O2', f'-I{ROOT}/common',
                           f'-I{ROOT}/firmware_stm32/App', *src, '-lm', '-o', so])
    fw = ctypes.CDLL(so)
    fw.App_Control.restype = Motor
    fw.App_Control.argtypes = [ctypes.c_int16, ctypes.c_int16]
    fw.App_Rx.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
    fw.App_Telemetry.restype = ctypes.c_size_t
    fw.App_Init(0)
    return fw


class VirtualMcu:
    """电机模型是假设值: PWM 1000 对应 1.0m/s, 死区 60, 时间常数 0.1s。"""

    def __init__(self, link='/tmp/car'):
        self.fw = load_firmware()
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.slave = slave
        if os.path.lexists(link):
            os.remove(link)
        os.symlink(os.ttyname(slave), link)
        os.set_blocking(self.master, False)
        self.sl = self.sr = 0.0              # 轮速 m/s
        self.acc_l = self.acc_r = 0.0        # 未满一个脉冲的余量
        self.ticks = 0
        self.tx = ctypes.create_string_buffer(128)

    def step(self):
        """运行一个 10ms 控制周期, 返回两轮实际速度。"""
        try:
            data = os.read(self.master, 4096)
            self.fw.App_Rx(data, len(data))
        except BlockingIOError:
            pass
        self.acc_l += self.sl * DT / M_PER_COUNT
        self.acc_r += self.sr * DT / M_PER_COUNT
        cl, cr = int(self.acc_l), int(self.acc_r)
        self.acc_l -= cl
        self.acc_r -= cr
        out = self.fw.App_Control(cl, cr)

        def plant(speed, pwm):
            goal = math.copysign(max(abs(pwm) - 60, 0) / 940.0, pwm)
            return speed + (goal - speed) * DT / (0.03 if out.brake else 0.1)

        self.sl, self.sr = plant(self.sl, out.left), plant(self.sr, out.right)
        self.ticks += 1
        if self.ticks % 2 == 0:
            n = self.fw.App_Telemetry(self.tx)
            try:
                os.write(self.master, self.tx.raw[:n])
            except BlockingIOError:
                pass
        return self.sl, self.sr


if __name__ == '__main__':
    mcu = VirtualMcu()
    print('虚拟单片机已启动: /tmp/car', flush=True)
    nxt = time.time()
    while True:
        mcu.step()
        nxt += DT
        time.sleep(max(0.0, nxt - time.time()))
