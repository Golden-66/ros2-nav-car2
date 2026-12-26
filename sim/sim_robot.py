"""软件在环: 用虚拟串口扮演 STM32 + 底盘, 同时发布模拟激光。base_driver 原样运行。"""
import json, math, os, pty, random, select, struct, sys, time, tty
import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan
import world

SCENARIO, OUT = sys.argv[1], sys.argv[2]
ANGLES = np.linspace(-math.pi, math.pi, 360, endpoint=False)
LASER_X = 0.08

def frame(values):
    b = bytes([0x5A, 0xA5, 0x02]) + struct.pack('<5f', *values)
    return b + bytes([sum(b) & 255, 13, 10])

def raycast(x, y, yaw, obs):
    dx, dy = np.cos(ANGLES + yaw), np.sin(ANGLES + yaw)
    best = np.full(360, 12.0)
    for x1, y1, x2, y2 in world.WALLS:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        den[np.abs(den) < 1e-9] = 1e-9
        t = ((x1 - x) * ey - (y1 - y) * ex) / den
        u = ((x1 - x) * dy - (y1 - y) * dx) / den
        hit = (t > 0) & (u >= 0) & (u <= 1)
        best[hit] = np.minimum(best[hit], t[hit])
    for cx, cy, r in world.PILLARS + obs:
        fx, fy = x - cx, y - cy
        b = fx * dx + fy * dy
        disc = b * b - (fx * fx + fy * fy - r * r)
        t = -b - np.sqrt(np.maximum(disc, 0))
        hit = (disc > 0) & (t > 0)
        best[hit] = np.minimum(best[hit], t[hit])
    return best

def main():
    random.seed(int(os.environ.get('SEED', '1')))
    m, s = pty.openpty()
    tty.setraw(s)
    if os.path.lexists('/tmp/car'):
        os.remove('/tmp/car')
    os.symlink(os.ttyname(s), '/tmp/car')
    os.set_blocking(m, False)
    rclpy.init()
    node = rclpy.create_node('sim_robot')
    pub = node.create_publisher(LaserScan, 'scan', 10)
    x, y, yaw, v, w = -2.0, 0.0, 0.0, 0.0, 0.0       # 真值
    ox, oy, oyaw = x * 0, 0.0, 0.0                   # 带误差的里程计
    cv = cw = 0.0
    last_cmd = 0.0
    rx = b''
    start = last = time.time()
    k = 0
    stats = {'collisions': 0, 'collisions_while_moving': 0, 'min_clearance': 9.0}
    touching = False
    while rclpy.ok():
        time.sleep(0.02)
        now = time.time()
        dt, last = now - last, now
        if select.select([m], [], [], 0)[0]:
            rx = (rx + os.read(m, 4096))[-280:]
            i = rx.rfind(b'\x5a\xa5\x01')
            while i >= 0 and len(rx) - i < 14:
                i = rx.rfind(b'\x5a\xa5\x01', 0, i)
            if i >= 0:
                f = rx[i:i + 14]
                if sum(f[:11]) & 255 == f[11]:
                    cv, cw = struct.unpack('<2f', f[3:11])
                    last_cmd = now
                rx = rx[i + 14:]
        if now - last_cmd > 0.5:                     # 与固件相同的超时停车
            cv = cw = 0.0
        a = min(dt / 0.15, 1.0)                      # 电机一阶滞后
        v += (cv - v) * a
        w += (cw - w) * a
        yaw += w * dt
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        mv = v * (1.02 + random.gauss(0, 0.02))      # 2% 标定误差 + 噪声
        mw = w * (0.98 + random.gauss(0, 0.02))
        oyaw += mw * dt
        ox += mv * math.cos(oyaw) * dt
        oy += mv * math.sin(oyaw) * dt
        try:
            os.write(m, frame((mv, mw, ox, oy, math.atan2(math.sin(oyaw), math.cos(oyaw)))))
        except BlockingIOError:
            pass
        obs = world.obstacles(SCENARIO, now - start)
        clear = min([3 - abs(x), 2 - abs(y)] +
                    [math.hypot(x - a_, y - b_) - r for a_, b_, r in world.PILLARS + obs]) - world.ROBOT_RADIUS
        stats['min_clearance'] = min(stats['min_clearance'], clear)
        if clear < 0 and not touching:
            stats['collisions'] += 1
            if abs(v) > 0.03:
                stats['collisions_while_moving'] += 1
            if obs:
                bearing = math.atan2(obs[0][1] - y, obs[0][0] - x) - yaw
                bearing = math.degrees(math.atan2(math.sin(bearing), math.cos(bearing)))
                stats.setdefault('events', []).append(dict(
                    v=round(v, 3), bearing_deg=round(bearing), x=round(x, 2), y=round(y, 2),
                    obstacle_y=round(obs[0][1], 2)))
        touching = clear < 0
        k += 1
        if k % 5 == 0:
            msg = LaserScan()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'laser_link'
            msg.angle_min = -math.pi
            msg.angle_increment = 2 * math.pi / 360
            msg.angle_max = math.pi - msg.angle_increment
            msg.range_min, msg.range_max = 0.1, 12.0
            r = raycast(x + LASER_X * math.cos(yaw), y + LASER_X * math.sin(yaw), yaw, obs)
            msg.ranges = [float(d + random.gauss(0, 0.01)) for d in r]
            pub.publish(msg)
            with open(OUT + '.tmp', 'w') as fp:
                json.dump(dict(stats, x=x, y=y), fp)
            os.replace(OUT + '.tmp', OUT)

main()
