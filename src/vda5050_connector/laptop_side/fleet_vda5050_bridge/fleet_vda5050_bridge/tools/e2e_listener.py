#!/usr/bin/env python3
"""End-to-end test of the laptop LISTENER (robots -> MQTT -> listener -> laptop ROS -> RMF adapters).

Fake robots (mock_agv) publish VDA 5050 state / visualization / connection on MQTT, in 4 processes:
   A  limo1, hiwonder1       normal + every 2 s invalid / impostor / wrong-version / non-JSON states (must be dropped)
   B  hiwonder2              sends only the REQUIRED batteryCharge (60 %), no optional batteryVoltage
   C  limo2                  killed hard (Last Will) and restarted during the test
   D  turtlebot1             badly localized (localizationScore 0.3)
The listener mirrors them onto the laptop's local ROS graph. The judge is the REAL, unmodified RMF adapter
code: RobotAPI from limo1_fleet_adapter, limo2_fleet_adapter, hiwonder_fleet_adapter and turtlebot_fleet_adapter
(their own configs from ~/ros2_fleet/src, read-only) - i.e. what RMF would see - plus direct topic checks.

  source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh
  ros2 run fleet_vda5050_bridge e2e_listener [--out DIR]
"""

import argparse
import json
import math
import os
import sys
import tempfile
import threading
import time

import yaml

from fleet_vda5050_bridge import config as config_mod
from fleet_vda5050_bridge.mqtt_link import MqttLink
from fleet_vda5050_bridge.tools import procs
from fleet_vda5050_bridge.tools.e2e_talker import find_test_config
from fleet_vda5050_bridge.vda5050 import messages as m
from fleet_vda5050_bridge.vda5050 import protocol as p

PKG = procs.PKG
SRC = os.path.join(os.path.expanduser('~'), 'ros2_fleet', 'src')
ADAPTERS = {   # package -> (config file of the REAL fleet adapter, robots)
    'limo1_fleet_adapter': ('limo1_fleet/config/limo1_fleet_config.yaml', ['limo1']),
    'limo2_fleet_adapter': ('limo2_fleet/config/limo2_fleet_config.yaml', ['limo2']),
    'hiwonder_fleet_adapter': ('hiwonder_rmf_fleet/config/hiwonder_fleet_config.yaml', ['hiwonder1', 'hiwonder2']),
    'turtlebot_fleet_adapter': ('turtlebot_rmf_fleet/config/turtlebot_fleet_config.yaml', ['turtlebot1']),
}
COV_GATE = 0.5                       # fleet_adapter.py of all four fleets
BAD_XY = {(99.0, 99.0), (88.0, 88.0), (77.0, 77.0)}   # poses only the injected invalid messages carry


class Checks:
    def __init__(self):
        self.items = []

    def __call__(self, name, ok, detail=''):
        self.items.append((name, bool(ok), detail))
        print(f"  {'PASS' if ok else 'FAIL'}  {name}{'  - ' + str(detail) if detail not in ('', None) else ''}",
              flush=True)

    def ok(self):
        return all(o for _, o, _ in self.items)


class Truth:
    """What the fake robots really sent (MQTT), to compare the ROS side with."""
    def __init__(self, cfg):
        self.vis, self.state, self.lock = {}, {}, threading.Lock()
        self.link = MqttLink(cfg.mqtt_host, cfg.mqtt_port, 'e2e_listener_truth', 5)
        for name, rc in cfg.robots.items():
            self.link.subscribe(rc.topic(p.VISUALIZATION), lambda _t, o, _r, n=name: self._set(self.vis, n, o))
            self.link.subscribe(rc.topic(p.STATE), lambda _t, o, _r, n=name: self._set(self.state, n, o))
        self.link.start()

    def _set(self, d, n, o):
        if not isinstance(o, dict) or o.get('serialNumber') != n or not isinstance(o.get('agvPosition'), dict):
            return                                         # junk / impostor
        if (o['agvPosition'].get('x'), o['agvPosition'].get('y')) in BAD_XY:
            return                                         # one of the injected invalid messages
        with self.lock:
            d[n] = o

    def pose(self, n):
        with self.lock:
            o = self.vis.get(n)
        return None if o is None else (o['agvPosition']['x'], o['agvPosition']['y'], o['agvPosition']['theta'])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='')
    args = ap.parse_args(argv)
    why = procs.preflight()
    if why:
        print(why)
        return 2
    out = args.out or tempfile.mkdtemp(prefix='vda5050_e2e_listener_')
    os.makedirs(out, exist_ok=True)
    cfg_path = find_test_config()
    cfg = config_mod.load(cfg_path)
    print(f'== e2e listener test | config {cfg_path} | logs in {out}', flush=True)

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    import tf2_ros

    c = Checks()
    agv = lambda robots, *extra: ['ros2', 'run', PKG, 'mock_agv', '--config', cfg_path, '--robots', robots, *extra]
    with procs.ProcessGroup() as group:
        group.start('listener', ['ros2', 'run', PKG, 'listener', '--ros-args', '-p', f'config:={cfg_path}'],
                    os.path.join(out, 'listener.log'))
        group.start('agv_A', agv('limo1,hiwonder1', '--inject-bad'), os.path.join(out, 'agv_A.log'))
        group.start('agv_B', agv('hiwonder2', '--charge-only', '--start-charge', '60'), os.path.join(out, 'agv_B.log'))
        group.start('agv_C', agv('limo2'), os.path.join(out, 'agv_C.log'))
        group.start('agv_D', agv('turtlebot1', '--score', '0.3'), os.path.join(out, 'agv_D.log'))
        if not procs.wait_for_line(os.path.join(out, 'listener.log'), 'MQTT: connected', 20):
            print('listener did not connect')
            return 1
        truth = Truth(cfg)

        rclpy.init()
        node = Node('e2e_listener_judge')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        seen = {'bad_tf': [], 'odom': {}, 'jack': [], 'states': None, 'tf_count': {}}
        node.create_subscription(TFMessage, '/tf', lambda msg: [
            (seen['tf_count'].__setitem__(t.child_frame_id, seen['tf_count'].get(t.child_frame_id, 0) + 1),
             seen['bad_tf'].append(t.child_frame_id) if (round(t.transform.translation.x, 1),
                                                          round(t.transform.translation.y, 1)) in BAD_XY else None)
            for t in msg.transforms], 100)
        for n in cfg.robots:
            node.create_subscription(Odometry, f'/{n}/odom', lambda msg, n=n: seen['odom'].__setitem__(n, msg), 10)
        node.create_subscription(String, '/limo2/jack_state', lambda msg: seen['jack'].append((time.monotonic(), msg.data)), latched)
        node.create_subscription(String, '/vda5050/robot_states', lambda msg: seen.__setitem__('states', json.loads(msg.data)), 10)
        tf_buffer = tf2_ros.Buffer()
        tf2_ros.TransformListener(tf_buffer, node, spin_thread=False)
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(node)
        threading.Thread(target=ex.spin, daemon=True).start()

        # the REAL RMF adapter APIs (they spin themselves)
        import importlib
        apis = {}
        for pkg, (rel, robots) in ADAPTERS.items():
            with open(os.path.join(SRC, rel)) as f:
                y = yaml.safe_load(f)
            api = importlib.import_module(f'{pkg}.RobotClientAPI').RobotAPI(y)
            for r in robots:
                apis[r] = api
        time.sleep(6.0)                       # let everything arrive (states 1 Hz, adapters subscribe)

        print('== 1. what the real RMF adapters see (RobotAPI.get_data)', flush=True)
        expect_soc = {'limo1': 0.8, 'limo2': 0.8, 'hiwonder1': 0.8, 'hiwonder2': 0.6, 'turtlebot1': 0.8}
        for r, soc in expect_soc.items():
            d = apis[r].get_data(r)
            tp = truth.pose(r)
            if d is None or tp is None:
                c(f'{r}: RobotAPI.get_data() returns pose + battery', False, f'data={d}, truth={tp}')
                continue
            dpos = math.hypot(d.position[0] - tp[0], d.position[1] - tp[1])
            dyaw = abs(m.normalize_angle(d.position[2] - tp[2]))
            c(f'{r}: pose from TF = robot agvPosition', dpos < 1e-3 and dyaw < 1e-3,
              f'({d.position[0]:.3f}, {d.position[1]:.3f}, {math.degrees(d.position[2]):.1f} deg)')
            c(f'{r}: battery SoC as RMF computes it = robot batteryCharge', abs(d.battery_soc - soc) < 0.005,
              f'{d.battery_soc:.3f} (expected {soc})' + (' from batteryCharge only' if r == 'hiwonder2' else ''))
            c(f'{r}: map = L1', d.map == 'L1')
        for r in ('limo1', 'limo2', 'hiwonder1', 'hiwonder2'):
            cov = apis[r].pose_covariance(r)
            c(f'{r}: AMCL cov[0] from localizationScore 0.97 -> passes RMF gate', abs(cov - 0.03) < 1e-6 and cov <= COV_GATE, f'{cov:.3f}')
        cov = apis['turtlebot1'].pose_covariance('turtlebot1')
        c('turtlebot1: localizationScore 0.3 -> cov 0.7 -> RMF would WITHHOLD its state', cov > COV_GATE, f'{cov:.3f}')
        c('limo2: RobotAPI.jack_state() = "0" (jack down) -> limo2 may bid for pallets', apis['limo2'].jack_state('limo2') == '0',
          apis['limo2'].jack_state('limo2'))

        print('== 2. topics, QoS and strictness', flush=True)
        late = {}
        for n in cfg.robots:                  # late-joining subscriber must still get the latched amcl_pose
            if n == 'ghost1':
                continue
            node.create_subscription(PoseWithCovarianceStamped, f'/{n}/amcl_pose',
                                     lambda msg, n=n: late.__setitem__(n, msg), latched)
        time.sleep(1.5)
        c('amcl_pose latched: a late subscriber gets it for all 5 robots', len(late) == 5, sorted(late))
        c('odom (twist) published for all 5 robots', len(seen['odom']) == 5, sorted(seen['odom']))
        c('no TF ever carried a pose from an invalid / impostor / wrong-version message', not seen['bad_tf'],
          seen['bad_tf'][:3])
        st = (seen['states'] or {}).get('robots', {})
        rej = {r: st.get(r, {}).get('messages', {}).get('rejected', 0) for r in ('limo1', 'hiwonder1')}
        c('invalid messages counted as REJECTED by the listener (robots of process A)', all(v >= 4 for v in rej.values()), rej)
        clean = {r: st.get(r, {}).get('messages', {}).get('rejected', 0) for r in ('limo2', 'hiwonder2', 'turtlebot1')}
        c('valid robots: nothing rejected', all(v == 0 for v in clean.values()), clean)
        c('robot_states: 5 robots online, ghost1 not', all(st.get(r, {}).get('online') for r in expect_soc)
          and not st.get('ghost1', {}).get('online'), {r: st.get(r, {}).get('online') for r in st})
        c('ghost1 (never online): no TF published for it', 'ghost1_base_footprint' not in seen['tf_count'])

        print('== 3. a moving robot (order sent straight over MQTT, as the talker would)', flush=True)
        start = truth.pose('limo1')
        hdr = p.HeaderFactory('AgileX', 'limo1')
        truth.link.publish_json(cfg.robots['limo1'].topic(p.ORDER),
                                m.navigation_order(hdr, 'e2e-move-1', start, (start[0] + 1.5, start[1], 0.0), 'L1', 0.25))
        errs, vx_max = [], 0.0
        for _ in range(12):
            time.sleep(0.25)
            tp, d = truth.pose('limo1'), apis['limo1'].get_data('limo1')
            if tp and d:
                errs.append(math.hypot(d.position[0] - tp[0], d.position[1] - tp[1]))
            o = seen['odom'].get('limo1')
            vx_max = max(vx_max, o.twist.twist.linear.x if o else 0.0)
        time.sleep(1.5)
        d, tp = apis['limo1'].get_data('limo1'), truth.pose('limo1')
        c('limo1 moved 1.5 m and RMF pose followed (TF updated while driving)',
          d and abs(d.position[0] - (start[0] + 1.5)) < 0.02, f'x {start[0]:.2f} -> {d.position[0]:.2f}' if d else d)
        c('RMF pose lag while driving <= one visualization period (0.2 s at 1 m/s)', errs and max(errs) <= 0.25,
          f'max {max(errs):.3f} m' if errs else errs)
        c('odom twist showed the motion', vx_max > 0.5, f'vx max {vx_max:.2f} m/s')

        print('== 4. robot dies (Last Will) and comes back', flush=True)
        group.kill_hard('agv_C')
        time.sleep(4.0)
        st = (seen['states'] or {}).get('robots', {})
        jack_now = seen['jack'][-1][1] if seen['jack'] else None
        c('limo2 killed: listener marks it offline', st.get('limo2', {}).get('online') is False,
          st.get('limo2', {}).get('connection'))
        c('limo2 killed: /limo2/jack_state -> OFFLINE (limo2 stops bidding for pallets)', jack_now == 'OFFLINE', jack_now)
        tf_age = None
        try:
            t = tf_buffer.lookup_transform('map', 'limo2_base_footprint', rclpy.time.Time())
            tf_age = (node.get_clock().now() - rclpy.time.Time.from_msg(t.header.stamp)).nanoseconds / 1e9
        except Exception:      # noqa: BLE001
            pass
        c('limo2 killed: its TF stops (RMF adapter ignores TF older than 1 s)', tf_age is not None and tf_age > 1.0,
          f'TF age {tf_age:.1f} s' if tf_age is not None else 'no TF')
        group.start('agv_C2', agv('limo2'), os.path.join(out, 'agv_C2.log'))
        time.sleep(5.0)
        d = apis['limo2'].get_data('limo2')
        st = (seen['states'] or {}).get('robots', {})
        c('limo2 restarted (headerIds start at 0 again): online, pose + jack back',
          st.get('limo2', {}).get('online') and apis['limo2'].jack_state('limo2') == '0' and d is not None,
          f"online={st.get('limo2', {}).get('online')} jack={apis['limo2'].jack_state('limo2')}")

        ex.shutdown()
        for api in set(apis.values()):              # the adapters' own executor threads first, then the nodes
            api.custom_executor.shutdown()
            api.spin_thread.join(timeout=2.0)
            api.destroy_node()
        node.destroy_node()
        rclpy.shutdown()
        truth.link.stop()
        group.stop_all()

    log = open(os.path.join(out, 'listener.log'), errors='replace').read()
    c('listener log has no Python traceback', 'Traceback' not in log)
    n_ok = sum(o for _, o, _ in c.items)
    print(f"== RESULT: {'ALL PASSED' if c.ok() else 'FAILED'} ({n_ok}/{len(c.items)}) | logs: {out}", flush=True)
    return 0 if c.ok() else 1


if __name__ == '__main__':
    sys.exit(main())
