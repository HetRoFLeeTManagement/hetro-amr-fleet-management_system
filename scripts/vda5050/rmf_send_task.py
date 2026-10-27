#!/usr/bin/env python3
"""rmf_send_task.py <fleet> <robot> <place> [timeout_s] - one RMF patrol for one robot, then follow it on /fleet_states
until the task is done and the robot is idle again (RMF then drives it back to its charger by itself).
  source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh;  python3 rmf_send_task.py limo2_fleet limo2 1
"""
import json, math, sys, time, uuid
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rmf_task_msgs.msg import ApiRequest, ApiResponse
from rmf_fleet_msgs.msg import FleetState

if len(sys.argv) < 4:
    print(__doc__); sys.exit(2)
fleet, robot, place = sys.argv[1:4]
tmo = float(sys.argv[4]) if len(sys.argv) > 4 else 180
rclpy.init(); n = rclpy.create_node('rmf_send_task')
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
pub = n.create_publisher(ApiRequest, '/task_api_requests', q)
t0 = time.time(); last = [None]; seen = [False]; rid = 'task_' + uuid.uuid4().hex[:8]
log = lambda s: print(f'{time.time() - t0:6.1f}s {s}', flush=True)
n.create_subscription(ApiResponse, '/task_api_responses',
                      lambda m: log(f'response: {m.json_msg[:200]}') if m.request_id == rid else None, q)
def on_fs(m):
    for r in m.robots:
        if m.name == fleet and r.name == robot:
            st = (r.task_id, round(r.location.x, 1), round(r.location.y, 1))
            if st != last[0]:
                last[0] = st
                log(f"task='{r.task_id}' pos=({r.location.x:.2f},{r.location.y:.2f},{math.degrees(r.location.yaw):.0f}deg) batt={r.battery_percent:.0f}%")
            seen[0] = seen[0] or bool(r.task_id)
n.create_subscription(FleetState, '/fleet_states', on_fs, 10)
time.sleep(1.5)
m = ApiRequest(); m.request_id = rid
m.json_msg = json.dumps({'type': 'robot_task_request', 'robot': robot, 'fleet': fleet,
                         'request': {'category': 'patrol', 'description': {'places': [place], 'rounds': 1}, 'requester': 'test'}})
pub.publish(m); log(f'sent {rid}: {robot} patrol -> {place}')
idle = None
while time.time() - t0 < tmo:
    rclpy.spin_once(n, timeout_sec=0.2)
    if seen[0] and last[0] and last[0][0] == '':
        idle = idle or time.time()
        if time.time() - idle > 5:
            log('task done'); break
    else:
        idle = None
else:
    log('TIMEOUT')
rclpy.shutdown()
