#!/usr/bin/env python3
"""End-to-end test of the ROBOT SIDE (fleet_vda5050_robot) on the laptop, against the laptop bridge:

  ROS domain 0 (= laptop):  mock_rmf scenario  ->  talker / listener
                                  |  MQTT (Mosquitto localhost:1883), VDA 5050 JSON
  ROS domain 1 (= robots):  fleet_vda5050_robot `robot` x5  ->  fake_stack (Nav2 action, TF, AMCL, odom, battery, jack)

Same RMF scenario as e2e_talker (--quick), but the AGV role is played by the real robot-side code driving a fake
ROS stack instead of mock_agv. Plus: every MQTT message schema-checked, heartbeat relayed into domain 1.

  source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh
  ros2 run fleet_vda5050_bridge e2e_robot [--out DIR]
"""

import argparse
import collections
import json
import os
import sys
import tempfile
import time

from fleet_vda5050_bridge.tools import procs
from fleet_vda5050_bridge.tools.e2e_talker import analyse, find_test_config

PKG = procs.PKG
ROBOTS = ['limo1', 'limo2', 'hiwonder1', 'hiwonder2', 'turtlebot1']
ROBOT_CFG = os.path.join(os.path.expanduser('~'), 'ros2_fleet', 'src', 'vda5050_connector', 'amr_side',
                         'fleet_vda5050_robot', 'config')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='')
    args = ap.parse_args(argv)
    why = procs.preflight()
    if why:
        print(why)
        return 2
    out = args.out or tempfile.mkdtemp(prefix='vda5050_e2e_robot_')
    os.makedirs(out, exist_ok=True)
    cfg = find_test_config()
    jsonl = os.path.join(out, 'mqtt.jsonl')
    if os.path.exists(jsonl):
        os.remove(jsonl)
    log = lambda n: os.path.join(out, f'{n}.log')
    d1 = {'ROS_DOMAIN_ID': '1'}
    print(f'== e2e ROBOT SIDE test | logs in {out}', flush=True)
    checks = []

    def check(name, ok, detail=''):
        checks.append(bool(ok))
        print(f"  {'PASS' if ok else 'FAIL'}  {name}{'  - ' + str(detail) if detail not in ('', None) else ''}", flush=True)

    with procs.ProcessGroup() as g:
        g.start('mqtt_monitor', ['ros2', 'run', PKG, 'mqtt_monitor', '--jsonl', jsonl, '--hide', 'visualization'], log('monitor'))
        time.sleep(1.0)
        g.start('fake_stack', ['ros2', 'run', 'fleet_vda5050_robot', 'fake_stack', '--robots', ','.join(ROBOTS)],
                log('fake_stack'), env=d1)
        time.sleep(2.0)
        for r in ROBOTS:
            g.start(f'robot_{r}', ['ros2', 'run', 'fleet_vda5050_robot', 'robot', '--ros-args', '-p',
                                   f'config:={ROBOT_CFG}/{r}.yaml', '-p', 'mqtt_host:=localhost'], log(f'robot_{r}'), env=d1)
        g.start('hb_echo', ['ros2', 'topic', 'echo', '/rmf_fleet_heartbeat', 'std_msgs/msg/Header'], log('hb_domain1'), env=d1)
        g.start('listener', ['ros2', 'run', PKG, 'listener', '--ros-args', '-p', f'config:={cfg}'], log('listener'))
        g.start('talker', ['ros2', 'run', PKG, 'talker', '--ros-args', '-p', f'config:={cfg}'], log('talker'))
        ok = all(procs.wait_for_line(log(f'robot_{r}'), 'MQTT: connected', 25) for r in ROBOTS) and \
            procs.wait_for_line(log('talker'), 'MQTT: connected', 20)
        print(f"  robot nodes + talker {'connected' if ok else 'NOT all connected'}", flush=True)
        time.sleep(4.0)                                         # first states, poses
        scen = g.start('mock_rmf', ['ros2', 'run', PKG, 'mock_rmf', 'scenario', '--quick'], log('scenario'))
        try:
            scen.wait(240)
        except Exception:      # noqa: BLE001
            print('  scenario timed out')
        scen_rc = scen.returncode if scen.returncode is not None else 1
        g.stop('mock_rmf')
        print(open(log('scenario')).read().rstrip(), flush=True)
        time.sleep(1.0)
        g.stop_all()

    print('== MQTT traffic + robot side checks', flush=True)
    for name, okk, detail in analyse(jsonl, log('talker'), True):
        if 'ghost1' in name or 'master presence' in name:
            continue
        check(name, okk, detail)
    msgs = [json.loads(line) for line in open(jsonl)]
    robot_side = collections.Counter(m['topic'].split('/')[3] + '/' + m['topic'].split('/')[4] for m in msgs
                                     if m['topic'].startswith('uagv/') and m['topic'].split('/')[4] in ('state', 'visualization', 'connection'))
    check('robot side published state, visualization and connection for all 5 robots',
          all(robot_side[f'{r}/{s}'] > 0 for r in ROBOTS for s in ('state', 'visualization', 'connection')),
          dict(sorted(robot_side.items())))
    conns = [m['payload'].get('connectionState') for m in msgs if m['topic'].endswith('/connection') and not m.get('retain')]
    check('robot side: ONLINE on connect, OFFLINE on clean stop (no CONNECTIONBROKEN)',
          conns.count('ONLINE') >= 5 and conns.count('OFFLINE') >= 5 and 'CONNECTIONBROKEN' not in conns,
          collections.Counter(conns))
    hb = open(log('hb_domain1'), errors='replace').read()
    fleets = {f for f in ('limo1_fleet', 'limo2_fleet', 'hiwonder_fleet', 'turtlebot_fleet') if f"frame_id: {f}" in hb}
    check('heartbeat relayed into the robots ROS graph as /rmf_fleet_heartbeat (all 4 fleets)', len(fleets) == 4, sorted(fleets))
    tb = [r for r in ROBOTS if 'Traceback' in open(log(f'robot_{r}'), errors='replace').read()]
    check('no traceback in the robot-side nodes', not tb, tb)
    all_ok = scen_rc == 0 and ok and all(checks)
    print(f"== RESULT: {'ALL PASSED' if all_ok else 'FAILED'} (scenario exit {scen_rc}, checks {sum(checks)}/{len(checks)}) | logs: {out}")
    return 0 if all_ok else 1


if __name__ == '__main__':
    sys.exit(main())
