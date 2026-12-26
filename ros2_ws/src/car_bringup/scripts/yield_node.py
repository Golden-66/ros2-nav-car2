#!/usr/bin/env python3
"""预测让行: 从激光中去掉静态地图点, 估计移动物体速度, 预计与规划路径冲突时停车等待。
cmd_vel -> 本节点 -> cmd_vel_safe。假设: 同一时刻只跟踪最近的一个目标, 且短时匀速。"""
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


class Yield(Node):
    def __init__(self):
        super().__init__('yield_node')
        p = self.declare_parameter
        self.horizon = p('horizon_s', 3.0).value
        self.clearance = p('clearance_m', 0.45).value      # 两个半径 + 余量
        self.speed = p('robot_speed', 0.3).value
        self.min_speed = p('min_obstacle_speed', 0.08).value
        self.grid = None
        self.path = []
        self.track = deque(maxlen=7)                       # (t, x, y)
        self.hold = False
        self.scan_time = 0.0
        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.create_subscription(Path, 'plan', self.on_plan, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.pub = self.create_publisher(Twist, 'cmd_vel_safe', 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, m):
        g = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width) > 50
        for _ in range(4):                                 # 膨胀 4 格, 容忍定位误差
            d = g.copy()
            d[1:] |= g[:-1]
            d[:-1] |= g[1:]
            d[:, 1:] |= g[:, :-1]
            d[:, :-1] |= g[:, 1:]
            g = d
        self.grid = g
        self.res = m.info.resolution
        self.origin = (m.info.origin.position.x, m.info.origin.position.y)

    def on_plan(self, m):
        self.path = [(q.pose.position.x, q.pose.position.y) for q in m.poses]

    def pose(self, frame):
        t = self.tf.lookup_transform('map', frame, Time()).transform
        yaw = 2.0 * math.atan2(t.rotation.z, t.rotation.w)
        return t.translation.x, t.translation.y, yaw

    def on_scan(self, s):
        if self.grid is None:
            return
        try:
            lx, ly, lyaw = self.pose('laser_link')
            rx, ry, ryaw = self.pose('base_footprint')
        except TransformException:
            return
        self.scan_time = now = self.now()
        r = np.array(s.ranges)
        a = lyaw + s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r < 3.0)
        x, y = lx + r[ok] * np.cos(a[ok]), ly + r[ok] * np.sin(a[ok])
        i = ((x - self.origin[0]) / self.res).astype(int)
        j = ((y - self.origin[1]) / self.res).astype(int)
        inside = (i >= 0) & (i < self.grid.shape[1]) & (j >= 0) & (j < self.grid.shape[0])
        free = np.zeros(len(x), bool)
        free[inside] = ~self.grid[j[inside], i[inside]]
        clusters = []
        for q in zip(x[free], y[free]):
            if clusters and math.dist(q, clusters[-1][-1]) < 0.15:
                clusters[-1].append(q)
            else:
                clusters.append([q])
        centers = [np.mean(c, axis=0) for c in clusters if len(c) >= 3]
        if not centers:
            if self.track and now - self.track[-1][0] > 0.5:
                self.track.clear()
            return
        c = min(centers, key=lambda q: math.dist(q, (rx, ry)))
        if self.track and math.dist(c, self.track[-1][1:]) > 0.3:
            self.track.clear()
        self.track.append((now, float(c[0]), float(c[1])))

    def conflict(self):
        if len(self.track) < 4 or self.now() - self.track[-1][0] > 0.5:
            return False
        h = np.array(self.track)
        t = h[:, 0] - h[-1, 0]
        vx, vy = np.polyfit(t, h[:, 1], 1)[0], np.polyfit(t, h[:, 2], 1)[0]
        if math.hypot(vx, vy) < self.min_speed:
            return False
        try:
            rx, ry, ryaw = self.pose('base_footprint')
        except TransformException:
            return False
        ox, oy = h[-1, 1], h[-1, 2]
        steps = np.arange(0.0, self.horizon + 0.01, 0.2)
        future = [(ox + vx * k, oy + vy * k) for k in steps]
        # 原地等待会被撞到时不停车, 继续按原指令走
        if min(math.dist((rx, ry), f) for f in future) < self.clearance - 0.05:
            return False
        route = [(rx, ry)]
        if self.path:
            n = min(range(len(self.path)), key=lambda k: math.dist(self.path[k], (rx, ry)))
            route += self.path[n:]
        else:
            route.append((rx + math.cos(ryaw), ry + math.sin(ryaw)))
        lengths = np.concatenate([[0], np.cumsum([math.dist(a, b) for a, b in zip(route, route[1:])])])
        xs, ys = [q[0] for q in route], [q[1] for q in route]
        for k, f in zip(steps, future):
            d = self.speed * k
            if math.dist((np.interp(d, lengths, xs), np.interp(d, lengths, ys)), f) < self.clearance:
                return True
        return False

    def on_cmd(self, cmd):
        stale = self.now() - self.scan_time > 0.5          # 收不到雷达/定位时停车
        hold = stale or self.conflict()
        if hold != self.hold:
            self.get_logger().info('让行停车' if hold else '恢复行驶')
            self.hold = hold
        self.pub.publish(Twist() if hold else cmd)


def main():
    rclpy.init()
    rclpy.spin(Yield())


if __name__ == '__main__':
    main()
