"""在两个点之间往返 N 次, 记录成功率、到点误差(真值)、耗时、碰撞。"""
import json, math, sys, time
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseWithCovarianceStamped

SCENARIO, N, STATE, OUT = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4]
rclpy.init()
node = rclpy.create_node('trials')
init = node.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

spin(10)
p = PoseWithCovarianceStamped()
p.header.frame_id = 'map'
p.pose.pose.position.x = -2.0
p.pose.pose.orientation.w = 1.0
p.pose.covariance[0] = p.pose.covariance[7] = 0.05
p.pose.covariance[35] = 0.03
init.publish(p)
spin(5)
client.wait_for_server()
results = []
for i in range(N):
    gx, yaw = (2.0, 0.0) if i % 2 == 0 else (-2.0, math.pi)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = gx
    goal.pose.pose.orientation.z = math.sin(yaw / 2)
    goal.pose.pose.orientation.w = math.cos(yaw / 2)
    t0 = time.time()
    fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut)
    handle = fut.result()
    status = -1
    if handle.accepted:
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res, timeout_sec=60)
        if res.done():
            status = res.result().status
        else:
            handle.cancel_goal_async()
            spin(2)
    spin(0.5)
    s = json.load(open(STATE))
    err = math.hypot(s['x'] - gx, s['y'])
    r = {'trial': i + 1, 'success': status == 4 and err < 0.35, 'error_m': round(err, 3),
         'time_s': round(time.time() - t0, 1), 'collisions_total': s['collisions'],
         'collisions_moving': s['collisions_while_moving'], 'min_clearance_m': round(s['min_clearance'], 3)}
    results.append(r)
    print(r, flush=True)
    json.dump({'scenario': SCENARIO, 'events': s.get('events', []), 'trials': results}, open(OUT, 'w'), indent=1)
