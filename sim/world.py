"""6m x 4m 的房间。静态地图只含墙和两根柱子; 测试障碍物不在地图里。"""
import math
import os
import random
WALLS = [(-3, -2, 3, -2), (3, -2, 3, 2), (3, 2, -3, 2), (-3, 2, -3, -2)]
PILLARS = [(-0.8, 1.0, 0.2), (0.9, -1.0, 0.2)]     # x, y, 半径
ROBOT_RADIUS = 0.15


def _schedule(seed, n=200):
    """横穿时间表: 每次横穿前随机停留 0~6 秒, 同一种子结果一致。"""
    rng, t, out = random.Random(seed), 0.0, []
    for i in range(n):
        t += rng.uniform(0.0, 6.0)
        out.append((t, i % 2))
        t += 10.0
    return out


_PLAN = _schedule(int(os.environ.get('SEED', '1')))


def obstacles(scenario, t):
    if scenario == 'box':          # 地图中没有的圆柱形障碍, 挡在直线路径上
        return [(0.0, 0.0, 0.2)]
    if scenario == 'moving':       # 以 0.2 m/s 往返横穿路线
        y = -1.0
        for start, direction in _PLAN:
            if t < start:
                break
            d = min((t - start) * 0.2, 2.0)
            y = d - 1.0 if direction == 0 else 1.0 - d
        return [(0.0, y, 0.15)]
    return []


def write_map(prefix, res=0.05):
    w, h = 124, 84
    ox, oy = -3.1, -2.1
    rows = []
    for j in reversed(range(h)):
        row = bytearray()
        for i in range(w):
            x, y = ox + (i + .5) * res, oy + (j + .5) * res
            occ = abs(x) >= 3 - res / 2 or abs(y) >= 2 - res / 2 or \
                any(math.hypot(x - a, y - b) <= r for a, b, r in PILLARS)
            row.append(0 if occ else 254)
        rows.append(bytes(row))
    with open(prefix + '.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (w, h) + b''.join(rows))
    with open(prefix + '.yaml', 'w') as f:
        f.write(f'image: {prefix}.pgm\nresolution: {res}\norigin: [{ox}, {oy}, 0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
