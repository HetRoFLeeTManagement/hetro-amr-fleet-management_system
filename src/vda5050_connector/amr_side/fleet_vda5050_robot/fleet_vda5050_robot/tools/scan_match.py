#!/usr/bin/env python3
"""scan_match.py <robot> <base_frame> - is the robot really where AMCL says? (runs ON the robot, read-only)

Projects the latest lidar scan onto the occupancy map at the TF pose map -> <base_frame> and prints the share of
scan points that land on (or next to) an occupied map cell.

Measured 2026-10-14 (robots on their docks, correctly localized): limo1 75 %, hiwonder1 57 %, hiwonder2 46 %,
turtlebot1 91 % (other robots / people next to a robot are not on the map and count as misses).
limo2 away from its dock with AMCL forced to the dock pose: 5 %.  -> below ~20 % the pose is wrong.

  source <workspace>/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0 \
      CYCLONEDDS_URI=file://<vda5050_ws>/cyclonedds_localhost.xml
  python3 scan_match.py limo2 limo2_base_footprint
"""

import math
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
import tf2_ros

GOOD = 0.20          # share of scan points on map walls below which the pose is reported as wrong


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    ns, base = sys.argv[1], sys.argv[2]
    rclpy.init()
    n = rclpy.create_node('scan_match')
    maps, scans = [], []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    for t in (f'/{ns}/map', '/map'):
        n.create_subscription(OccupancyGrid, t, maps.append, latched)
    n.create_subscription(LaserScan, f'/{ns}/scan', scans.append, qos_profile_sensor_data)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n, spin_thread=False)
    t0 = time.time()
    while time.time() - t0 < 6:
        rclpy.spin_once(n, timeout_sec=0.05)
    if not maps or not scans:
        print(f'{ns}: no map ({len(maps)}) or no scan ({len(scans)}) - is the robot stack (bringup + Nav2) running?')
        return 1
    m, s = maps[-1], scans[-1]
    r, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
    w, h = m.info.width, m.info.height
    occupied = {i for i, v in enumerate(m.data) if v > 50}
    try:
        lidar = buf.lookup_transform(base, s.header.frame_id, Time()).transform.translation
        t = buf.lookup_transform('map', base, Time())
    except Exception as e:      # noqa: BLE001
        print(f'{ns}: TF missing ({type(e).__name__}) - Nav2 / AMCL not running?')
        return 1
    q = t.transform.rotation
    x, y = t.transform.translation.x, t.transform.translation.y
    th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    hit = total = 0
    for k, rng in enumerate(s.ranges):
        if not (s.range_min < rng < min(s.range_max, 8.0)):
            continue
        a = th + s.angle_min + k * s.angle_increment
        px = x + lidar.x * math.cos(th) + rng * math.cos(a)
        py = y + lidar.x * math.sin(th) + rng * math.sin(a)
        cx, cy = int((px - ox) / r), int((py - oy) / r)
        total += 1
        if any(((cy + dy) * w + cx + dx) in occupied
               for dx in (-1, 0, 1) for dy in (-1, 0, 1) if 0 <= cx + dx < w and 0 <= cy + dy < h):
            hit += 1
    share = hit / max(total, 1)
    print(f'{ns}: pose ({x:.2f}, {y:.2f}, {math.degrees(th):.0f} deg), {total} scan points, '
          f'{100 * share:.0f} % on map walls -> {"pose fits the map" if share >= GOOD else "POSE WRONG - relocalize"}')
    rclpy.shutdown()
    return 0 if share >= GOOD else 3


if __name__ == '__main__':
    sys.exit(main())
