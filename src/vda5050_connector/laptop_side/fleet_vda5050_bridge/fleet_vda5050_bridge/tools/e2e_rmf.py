#!/usr/bin/env python3
"""Full-loop test with the REAL Open-RMF on localhost and fake robots behind VDA 5050 / MQTT:

  rmf_traffic_schedule + rmf_task_dispatcher + the 4 real fleet adapters (limo1_fleet, limo2_fleet,
  hiwonder_fleet, turtlebot_fleet - their own configs + nav graph from ~/ros2_fleet/src, unchanged)
     | ROS (CycloneDDS 127.0.0.1, domain 0)
  talker + listener (this package)
     | MQTT (Mosquitto localhost:1883) - VDA 5050 order / instantActions / state / visualization / connection
  mock_agv (5 fake robots)

Tasks are submitted exactly like the dashboard / wms_v2.py do (/task_api_requests), then checked:
  * 3 patrols complete (RMF auction picks the robots), a pallet delivery 1 -> 2 is awarded to limo2 only and
    completes (load/unload via payload_handler -> /limo2/jack_up|down -> VDA pick/drop), a small_box delivery
    is rejected (no fleet can carry it), every MQTT message is valid VDA 5050, robots return to their docks.
Nothing is sent to a real robot: ROS is loopback-only and the robots are fakes on the local broker.

  source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh
  ros2 run fleet_vda5050_bridge e2e_rmf [--out DIR]
"""

import argparse
import collections
import json
import math
import os
import sys
import tempfile
import threading
import time
import uuid

from fleet_vda5050_bridge.tools import procs
from fleet_vda5050_bridge.tools.e2e_talker import find_test_config

PKG = procs.PKG
SRC = os.path.join(os.path.expanduser('~'), 'ros2_fleet', 'src')
GRAPH = os.path.join(SRC, 'limo_rmf_fleet', 'nav_graph', '0.yaml')
ADAPTERS = [   # (name, package, config, nav graph) - exactly as in FMS_STARTUP_FOR_DASHBOARD.md
    ('limo1_fleet', 'limo1_fleet_adapter', 'limo1_fleet/config/limo1_fleet_config.yaml', GRAPH),
    ('limo2_fleet', 'limo2_fleet_adapter', 'limo2_fleet/config/limo2_fleet_config.yaml', GRAPH),
    ('hiwonder_fleet', 'hiwonder_fleet_adapter', 'hiwonder_rmf_fleet/config/hiwonder_fleet_config.yaml',
     os.path.join(SRC, 'hiwonder_rmf_fleet', 'nav_graph', '0.yaml')),
    ('turtlebot_fleet', 'turtlebot_fleet_adapter', 'turtlebot_rmf_fleet/config/turtlebot_fleet_config.yaml',
     os.path.join(SRC, 'turtlebot_rmf_fleet', 'nav_graph', '0.yaml')),
]
DOCKS = {'limo1': (0.0, 2.90), 'limo2': (0.0, 3.75), 'hiwonder1': (0.0, 4.60), 'hiwonder2': (0.0, 5.40),
         'turtlebot1': (0.0, 6.25)}
DISPATCH_STATUS = {0: 'uninitialized', 1: 'queued', 2: 'selected', 3: 'dispatched', 4: 'failed_to_assign',
                   5: 'canceled_in_flight'}
RMF_PROGRAMS = ('rmf_traffic_schedule', 'rmf_task_dispatcher', 'fleet_adapter')


def patrol(place):
    return {'type': 'dispatch_task_request',
            'request': {'category': 'patrol', 'description': {'places': [place], 'rounds': 1}, 'requester': 'e2e_rmf'}}


def delivery(pickup, dropoff, sku):
    load = [{'sku': sku, 'quantity': 1}]
    return {'type': 'dispatch_task_request',
            'request': {'category': 'delivery',
                        'description': {'pickup': {'place': pickup, 'payload': load},
                                        'dropoff': {'place': dropoff, 'payload': load}},
                        'requester': 'e2e_rmf'}}


def other_rmf_running():
    found = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            args = [a.decode(errors='replace') for a in open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')[:2]]
        except OSError:
            continue
        if any(a.rsplit('/', 1)[-1] in RMF_PROGRAMS for a in args):
            found.append(pid)
    return found


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='')
    ap.add_argument('--timeout', type=float, default=240.0, help='max seconds for all tasks')
    args = ap.parse_args(argv)
    why = procs.preflight()
    if why:
        print(why)
        return 2
    others = other_rmf_running()
    if others:
        print(f'Open-RMF processes are already running (pids {" ".join(others)}) - stop them first '
              f'(this test starts its own schedule, dispatcher and adapters).')
        return 2
    out = args.out or tempfile.mkdtemp(prefix='vda5050_e2e_rmf_')
    os.makedirs(out, exist_ok=True)
    cfg = find_test_config()
    jsonl = os.path.join(out, 'mqtt.jsonl')
    if os.path.exists(jsonl):
        os.remove(jsonl)
    log = lambda name: os.path.join(out, f'{name}.log')
    print(f'== e2e with real Open-RMF | logs in {out}', flush=True)

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rmf_task_msgs.msg import ApiRequest, ApiResponse, DispatchStates
    from std_msgs.msg import String

    checks = []

    def check(name, ok, detail=''):
        checks.append((name, bool(ok)))
        print(f"  {'PASS' if ok else 'FAIL'}  {name}{'  - ' + str(detail) if detail not in ('', None) else ''}", flush=True)

    with procs.ProcessGroup() as group:
        group.start('mqtt_monitor', ['ros2', 'run', PKG, 'mqtt_monitor', '--jsonl', jsonl, '--hide', 'visualization'],
                    log('monitor'))
        group.start('mock_agv', ['ros2', 'run', PKG, 'mock_agv', '--config', cfg, '--robots',
                                 'limo1,limo2,hiwonder1,hiwonder2,turtlebot1', '--speed', '1.5'], log('agv'))
        group.start('listener', ['ros2', 'run', PKG, 'listener', '--ros-args', '-p', f'config:={cfg}'], log('listener'))
        group.start('talker', ['ros2', 'run', PKG, 'talker', '--ros-args', '-p', f'config:={cfg}'], log('talker'))
        group.start('schedule', ['ros2', 'run', 'rmf_traffic_ros2', 'rmf_traffic_schedule'], log('schedule'))
        time.sleep(2.0)
        group.start('dispatcher', ['ros2', 'run', 'rmf_task_ros2', 'rmf_task_dispatcher'], log('dispatcher'))
        time.sleep(2.0)
        for fleet, pkg, conf, graph in ADAPTERS:
            group.start(fleet, ['ros2', 'run', pkg, 'fleet_adapter', '-c', os.path.join(SRC, conf), '-n', graph],
                        log(fleet))
        print('== 1. real fleet adapters register the robots they see through the bridge', flush=True)
        for fleet, *_ in ADAPTERS:
            ok = procs.wait_for_line(log(fleet), 'Registered', 120)
            line = [ln for ln in open(log(fleet), errors='replace') if 'Registered' in ln]
            check(f'{fleet}: all robots registered', ok and line and 'Registered' in line[-1]
                  and line[-1].split('Registered')[1].split('robots')[0].strip().split('/')[0]
                  == line[-1].split('Registered')[1].split('robots')[0].strip().split('/')[1],
                  line[-1].split(']: ')[-1].strip() if line else 'no "Registered" line')
        time.sleep(3.0)

        rclpy.init()
        node = Node('e2e_rmf_judge')
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        req_pub = node.create_publisher(ApiRequest, '/task_api_requests', latched)
        lock = threading.Lock()
        resp, dispatch, tstate, fleet_loc, jack = {}, {}, {}, {}, []

        def on_resp(msg):
            try:
                j = json.loads(msg.json_msg)
            except ValueError:
                return
            with lock:
                resp[msg.request_id] = j

        def on_dispatch(msg):
            with lock:
                for d in list(msg.active) + list(msg.finished):
                    dispatch[d.task_id] = (DISPATCH_STATUS.get(d.status, d.status), d.assignment.fleet_name,
                                           d.assignment.expected_robot_name)

        def on_task(msg):
            j = json.loads(msg.data).get('data', {})
            tid = (j.get('booking') or {}).get('id')
            if tid:
                with lock:
                    tstate[tid] = (j.get('status'), (j.get('assigned_to') or {}).get('name'))

        def on_fleet(msg):
            j = json.loads(msg.data).get('data', {})
            with lock:
                for name, r in (j.get('robots') or {}).items():
                    fleet_loc[name] = (r.get('location', {}).get('x'), r.get('location', {}).get('y'), r.get('status'))

        node.create_subscription(ApiResponse, '/task_api_responses', on_resp, latched)
        # the dispatcher publishes with rclcpp::ServicesQoS().reliable() = VOLATILE: a latched (transient-local)
        # subscriber is QoS-incompatible under DDS and would receive nothing
        node.create_subscription(DispatchStates, '/dispatch_states', on_dispatch,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        node.create_subscription(String, '/task_state_update', on_task, latched)
        node.create_subscription(String, '/fleet_state_update', on_fleet, latched)
        node.create_subscription(String, '/limo2/jack_state',
                                 lambda msg: jack.append(msg.data) if not jack or jack[-1] != msg.data else None,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(node)
        threading.Thread(target=ex.spin, daemon=True).start()
        time.sleep(2.0)

        print('== 2. tasks submitted like the dashboard does (/task_api_requests)', flush=True)
        tasks = {'patrol PIKACHU': patrol('PIKACHU'), 'patrol 14': patrol('14'), 'patrol 3': patrol('3'),
                 'delivery pallet 1->2': delivery('1', '2', 'pallet'),
                 'delivery small_box 7->13': delivery('7', '13', 'small_box')}
        req_ids = {}
        for label, body in tasks.items():
            rid = f'e2e_{uuid.uuid4().hex[:8]}'
            req_ids[label] = rid
            req_pub.publish(ApiRequest(request_id=rid, json_msg=json.dumps(body)))
            print(f'  sent {label} ({rid})', flush=True)
            time.sleep(0.5)

        def task_id(label):
            with lock:
                j = resp.get(req_ids[label]) or {}
            return (j.get('state') or {}).get('booking', {}).get('id')

        t0 = time.monotonic()
        final = {}
        while time.monotonic() - t0 < args.timeout:
            with lock:
                ts, ds = dict(tstate), dict(dispatch)
            for label in tasks:
                tid = task_id(label)
                if not tid:
                    continue
                st = ts.get(tid, (None, None))[0]
                dst = ds.get(tid, (None,))[0]
                if st in ('completed', 'failed', 'canceled', 'killed') or dst == 'failed_to_assign':
                    final[label] = (st, dst, ts.get(tid, (None, None))[1], ds.get(tid, (None, None, None)))
            if len(final) == len(tasks):
                break
            time.sleep(1.0)
        print(f'== 3. results after {time.monotonic() - t0:.0f} s', flush=True)
        for label in tasks:
            st, dst, robot, d = final.get(label, (None, None, None, None))
            print(f'  {label:<26} task {task_id(label)}: status={st} dispatch={dst} robot={robot or (d or [None]*3)[2]}',
                  flush=True)
        for label in ('patrol PIKACHU', 'patrol 14', 'patrol 3'):
            check(f'{label}: completed by a robot through VDA 5050', final.get(label, (None,))[0] == 'completed',
                  final.get(label, (None, None, None))[2])
        st, dst, robot, d = final.get('delivery pallet 1->2', (None, None, None, None))
        check('pallet delivery: awarded to limo2_fleet / limo2 and completed',
              st == 'completed' and robot == 'limo2' and d and d[1] == 'limo2_fleet', f'{st}, {d}')
        check('limo2 jack seen through the listener: 0 -> MOVING_UP -> 1 -> MOVING_DOWN -> 0',
              jack[:5] == ['0', 'MOVING_UP', '1', 'MOVING_DOWN', '0'], jack)
        st, dst, robot, d = final.get('delivery small_box 7->13', (None, None, None, None))
        check('small_box delivery rejected (no fleet carries it)', dst == 'failed_to_assign', f'dispatch {dst}')

        print('== 4. idle behaviour: robots return to their docks (RMF finishing_request: charge)', flush=True)
        t1, back = time.monotonic(), {}
        while time.monotonic() - t1 < 90:
            with lock:
                loc = dict(fleet_loc)
            back = {r: loc.get(r) and loc[r][0] is not None and math.hypot(loc[r][0] - x, loc[r][1] - y) < 0.3
                    for r, (x, y) in DOCKS.items()}
            if all(back.values()):
                break
            time.sleep(1.0)
        with lock:
            loc = dict(fleet_loc)
        check('RMF /fleet_state_update: all 5 robots back on their docks', all(back.values()),
              {r: (round(v[0], 2), round(v[1], 2), v[2]) for r, v in loc.items() if v and v[0] is not None})

        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        group.stop_all()

    msgs = [json.loads(line) for line in open(jsonl)]
    bad = [mm for mm in msgs if mm['schema_errors']]
    kinds = collections.Counter(mm['topic'].rsplit('/', 1)[1] for mm in msgs if mm['topic'].startswith('uagv/'))
    acts = [a['actionType'] for mm in msgs if mm['topic'] == 'uagv/v2/AgileX/limo2/order'
            for n in mm['payload']['nodes'] for a in n['actions']]
    print('== 5. what went over MQTT', flush=True)
    check('every VDA 5050 message valid against the official 2.0.0 schema', not bad,
          f'{len(msgs)} messages {dict(kinds)}')
    check('limo2 received exactly one pick and one drop order', acts.count('pick') == 1 and acts.count('drop') == 1, acts)
    tb = []
    for f in ('talker', 'listener', *[a[0] for a in ADAPTERS]):
        text = open(log(f), errors='replace').read()
        # the fleet adapters always print ExternalShutdownException tracebacks when stopped with SIGINT
        # (their own spin threads) - only tracebacks BEFORE the shutdown count
        before = text.split('signal_handler(SIGINT/SIGTERM)')[0]
        tb += [f] * before.count('Traceback')
    check('no Python traceback while running (talker, listener, fleet adapters)', not tb, tb)
    n_ok = sum(ok for _, ok in checks)
    all_ok = n_ok == len(checks)
    print(f"== RESULT: {'ALL PASSED' if all_ok else 'FAILED'} ({n_ok}/{len(checks)}) | logs: {out}", flush=True)
    return 0 if all_ok else 1


if __name__ == '__main__':
    sys.exit(main())
