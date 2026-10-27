#!/usr/bin/env python3
"""Cross-check: robot's OWN ROS data (native, e.g. over Zenoh) vs the bridge's MIRROR (via VDA 5050 / MQTT).

Run the same command twice at the same time, in two shells with different ROS environments:
  native:  (zenoh0 env)      ros2 run fleet_vda5050_bridge cross_check record --robots limo1,hiwonder1 --out native.jsonl
  mirror:  (env_localhost)   ros2 run fleet_vda5050_bridge cross_check record --robots limo1,hiwonder1 --out mirror.jsonl
then:                        ros2 run fleet_vda5050_bridge cross_check compare native.jsonl mirror.jsonl
Every 0.2 s per robot: TF map->base (x, y, yaw), amcl_pose cov[0], battery volts, odom vx.
"""

import argparse
import bisect
import json
import math
import sys
import time

from fleet_vda5050_bridge import config as config_mod


def record(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import UInt16
    import tf2_ros
    cfg = config_mod.load(args.config)
    robots = [cfg.robots[r] for r in args.robots.split(',')]
    rclpy.init()
    node = Node(f'cross_check_{int(time.time()) % 100000}')
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node, spin_thread=True)
    last = {r.name: {} for r in robots}
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for r in robots:
        n = r.name
        node.create_subscription(PoseWithCovarianceStamped, f'/{n}/amcl_pose',
                                 lambda m, n=n: last[n].__setitem__('cov0', m.pose.covariance[0]), latched)
        node.create_subscription(Odometry, f'/{n}/odom',
                                 lambda m, n=n: last[n].__setitem__('vx', m.twist.twist.linear.x), qos_profile_sensor_data)
        b = r.battery
        if b.type == 'limo_status':
            from limo_msgs.msg import LimoStatus
            node.create_subscription(LimoStatus, b.topic, lambda m, n=n: last[n].__setitem__('volts', m.battery_voltage),
                                     qos_profile_sensor_data)
        elif b.type == 'uint16_mv':
            node.create_subscription(UInt16, b.topic, lambda m, n=n: last[n].__setitem__('volts', m.data / 1000.0),
                                     qos_profile_sensor_data)
        else:
            node.create_subscription(BatteryState, b.topic, lambda m, n=n: last[n].__setitem__('volts', m.voltage),
                                     qos_profile_sensor_data)
    out = open(args.out, 'w')
    t_end = time.time() + args.seconds
    while time.time() < t_end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.time()
        if now - last.get('_t', 0) < 0.2:
            continue
        last['_t'] = now
        for r in robots:
            rec = {'t': now, 'robot': r.name, **last[r.name]}
            try:
                tr = buf.lookup_transform('map', r.base_frame, Time())
                q = tr.transform.rotation
                rec.update(x=tr.transform.translation.x, y=tr.transform.translation.y,
                           yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                           tf_age=(node.get_clock().now() - Time.from_msg(tr.header.stamp)).nanoseconds / 1e9)
            except Exception:      # noqa: BLE001
                pass
            out.write(json.dumps(rec) + '\n')
    out.close()
    node.destroy_node()
    rclpy.shutdown()
    return 0


def compare(args):
    def load(p):
        d = {}
        for line in open(p):
            r = json.loads(line)
            d.setdefault(r['robot'], []).append(r)
        return d
    nat, mir = load(args.native), load(args.mirror)
    ok_all = True
    for robot in sorted(nat):
        a, b = nat[robot], mir.get(robot, [])
        bt = [r['t'] for r in b]
        dp, dy, dc, dv = [], [], [], []
        for ra in a:
            i = bisect.bisect_left(bt, ra['t'])
            cands = [b[j] for j in (i - 1, i) if 0 <= j < len(b) and abs(b[j]['t'] - ra['t']) <= 0.15]
            if not cands:
                continue
            rb = min(cands, key=lambda r: abs(r['t'] - ra['t']))
            if 'x' in ra and 'x' in rb:
                dp.append(math.hypot(ra['x'] - rb['x'], ra['y'] - rb['y']))
                dy.append(abs(math.atan2(math.sin(ra['yaw'] - rb['yaw']), math.cos(ra['yaw'] - rb['yaw']))))

        # battery: the robot side samples it into `state` once per second, so the mirrored value must equal one of
        # the native values of the preceding window (not necessarily the one at the same instant)
        # AMCL covariance: forwarded at <= 2 Hz (and only changes on AMCL updates) -> same windowed comparison;
        # mirror cov0 = 1 - clamp(1 - native cov0, 0, 1)
        nat_c = [(r['t'], 1 - max(0.0, min(1.0, 1 - r['cov0']))) for r in a if 'cov0' in r]
        for rb in b:
            if 'cov0' not in rb:
                continue
            win = [c for t, c in nat_c if rb['t'] - 2.0 <= t <= rb['t'] + 0.1]
            if win:
                dc.append(min(abs(rb['cov0'] - c) for c in win))
        nat_v = [(r['t'], r['volts']) for r in a if 'volts' in r]
        for rb in b:
            if 'volts' not in rb:
                continue
            win = [v for t, v in nat_v if rb['t'] - 2.0 <= t <= rb['t'] + 0.1]
            if win:
                dv.append(min(abs(rb['volts'] - v) for v in win))
        mx = lambda v: max(v) if v else float('nan')
        med = lambda v: sorted(v)[len(v) // 2] if v else float('nan')
        moving = any(abs(r.get('vx', 0)) > 0.02 for r in a)
        ok = bool(dp) and mx(dp) < (0.15 if moving else 0.01) and mx(dy) < (0.2 if moving else 0.01) \
            and (not dv or med(dv) < 0.001) and (not dc or med(dc) < 1e-6)
        ok_all &= ok
        print(f"{robot:<11} {'MATCH' if ok else 'MISMATCH'}  pairs {len(dp)}{' (moving)' if moving else ''} | "
              f"pose diff median {med(dp) * 100:.2f} cm max {mx(dp) * 100:.2f} cm | yaw max {math.degrees(mx(dy)):.2f} deg | "
              f"battery: mirror = a native value of the last 2 s, median {med(dv) * 1000:.1f} / max {mx(dv) * 1000:.0f} mV ({len(dv)}) | cov0 (windowed) median {med(dc):.5f} max {mx(dc):.4f} ({len(dc)})")
    return 0 if ok_all else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record')
    r.add_argument('--robots', required=True)
    r.add_argument('--seconds', type=float, default=30)
    r.add_argument('--out', required=True)
    r.add_argument('--config', default=None)
    c = sub.add_parser('compare')
    c.add_argument('native')
    c.add_argument('mirror')
    args = ap.parse_args(argv)
    return record(args) if args.cmd == 'record' else compare(args)


if __name__ == '__main__':
    sys.exit(main())
