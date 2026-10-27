#!/usr/bin/env python3
"""End-to-end test of the laptop talker, everything on this machine:

   mock_rmf (ROS) --navigate/cancel/jack/initialpose/goal_pose/heartbeat--> talker (ROS + MQTT)
        --order/instantActions/heartbeat--> Mosquitto --> mock_agv (fake robots) --state--> talker

   1. starts mqtt_monitor (records + schema-checks every MQTT message), mock_agv, talker
   2. runs `mock_rmf scenario` (checks every ROS-side result: SUCCEEDED / CANCELED / ABORTED / ...)
   3. stops everything gracefully and checks the recorded MQTT traffic
Exit code 0 = everything passed. Logs + mqtt.jsonl are kept in --out.

  source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh
  ros2 run fleet_vda5050_bridge e2e_talker [--quick] [--out DIR]
"""

import argparse
import collections
import json
import os
import subprocess
import sys
import tempfile
import time

from fleet_vda5050_bridge.tools import procs

PKG = procs.PKG



def find_test_config():
    here = os.path.dirname(os.path.abspath(__file__))
    for base in (os.path.join(here, '..', '..'),                        # source tree / symlink install
                 os.path.join(os.path.expanduser('~'), 'ros2_fleet', 'src', 'vda5050_connector',
                              'laptop_side', PKG)):
        p = os.path.realpath(os.path.join(base, 'test', 'config', 'bridge_test.yaml'))
        if os.path.isfile(p):
            return p
    raise FileNotFoundError('test/config/bridge_test.yaml not found')





def analyse(jsonl, talker_log, quick):
    msgs = [json.loads(line) for line in open(jsonl)]
    checks = []

    def check(name, ok, detail=''):
        checks.append((name, bool(ok), detail))

    def payloads(topic_end):
        return [m['payload'] for m in msgs if m['topic'].endswith(topic_end) and isinstance(m['payload'], dict)]

    bad = [m for m in msgs if m['schema_errors']]
    check('every VDA 5050 message valid against the official 2.0.0 schema', not bad,
          f'{len(msgs)} messages, {len(bad)} invalid' + (f": {bad[0]['topic']} {bad[0]['schema_errors'][:2]}" if bad else ''))

    orders = collections.Counter(m['topic'].split('/')[3] for m in msgs if m['topic'].endswith('/order'))
    check('orders sent to limo1, limo2, hiwonder1, hiwonder2, turtlebot1',
          all(orders[r] > 0 for r in ('limo1', 'limo2', 'hiwonder1', 'hiwonder2', 'turtlebot1')), dict(orders))
    check('no order ever sent to the offline robot ghost1', orders['ghost1'] == 0)

    cancels = [m['topic'].split('/')[3] for m in msgs if m['topic'].endswith('/instantActions')
               and any(a['actionType'] == 'cancelOrder' for a in m['payload']['actions'])]
    check('cancelOrder sent (hiwonder1 cancel, turtlebot1 preemption)',
          'hiwonder1' in cancels and 'turtlebot1' in cancels, collections.Counter(cancels))

    limo2_actions = [a['actionType'] for o in payloads('AgileX/limo2/order') for n in o['nodes'] for a in n['actions']]
    check('limo2 pick and drop sent as node actions of one-node orders',
          'pick' in limo2_actions and 'drop' in limo2_actions, limo2_actions)
    one_node = all(len(o['nodes']) == 1 and not o['edges'] for o in payloads('AgileX/limo2/order')
                   if any(n['actions'] for n in o['nodes']))
    check('pick/drop orders have exactly one node and no edges', one_node)

    ip = [a for m in payloads('Hiwonder/hiwonder2/instantActions') for a in m['actions'] if a['actionType'] == 'initPosition']
    params = {kv['key']: kv['value'] for kv in ip[0]['actionParameters']} if ip else {}
    check('hiwonder2 initialpose -> initPosition(x=0, y=5.4, theta=-90 deg, mapId L1)',
          ip and abs(params['x']) < 1e-6 and abs(params['y'] - 5.4) < 1e-6 and abs(params['theta'] + 1.5708) < 1e-3
          and params['mapId'] == 'L1', params)

    gp = [o for o in payloads('AgileX/limo1/order')
          if abs(o['nodes'][-1]['nodePosition']['x']) < 1e-6 and abs(o['nodes'][-1]['nodePosition']['y'] - 2.9) < 1e-6]
    check('limo1 goal_pose -> order to (0, 2.9)', gp)

    nav = [o for o in payloads('/order') if len(o['nodes']) == 2]
    shape_ok = all([n['sequenceId'] for n in o['nodes']] == [0, 2] and [e['sequenceId'] for e in o['edges']] == [1]
                   and all(n['released'] for n in o['nodes']) for o in nav)
    check('every navigation order = node0 (robot pose) -> edge1 -> node2 (goal), all released', nav and shape_ok,
          f'{len(nav)} navigation orders')

    hb = collections.defaultdict(list)
    for m in msgs:
        if m['topic'].startswith('fms/v1/heartbeat/'):
            hb[m['topic'].rsplit('/', 1)[1]].append(m['t'])
    rates = {f: round((len(ts) - 1) / (ts[-1] - ts[0]), 2) if len(ts) > 1 else 0 for f, ts in hb.items()}
    check('heartbeat forwarded for all 4 fleets at ~2 Hz',
          set(rates) >= {'limo1_fleet', 'limo2_fleet', 'hiwonder_fleet', 'turtlebot_fleet'}
          and all(1.6 <= r <= 2.4 for r in rates.values()), rates)

    # retain=True = the broker replaying the last message of an EARLIER run when we subscribed - skip it
    master = [m['payload'].get('state') for m in msgs
              if m['topic'] == 'fms/v1/master/connection' and not m.get('retain')]
    check('master presence: ONLINE at start, OFFLINE at clean shutdown (no CONNECTIONBROKEN)',
          master[:1] == ['ONLINE'] and master[-1:] == ['OFFLINE'] and 'CONNECTIONBROKEN' not in master, master)

    log = open(talker_log, errors='replace').read()
    check('talker log has no Python traceback', 'Traceback' not in log)
    return checks


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--quick', action='store_true', help='skip the slow timeout checks of the scenario')
    ap.add_argument('--out', default='', help='directory for logs (default: a new temp dir)')
    args = ap.parse_args(argv)

    why = procs.preflight()
    if why:
        print(why)
        return 2
    out = args.out or tempfile.mkdtemp(prefix='vda5050_e2e_')
    os.makedirs(out, exist_ok=True)
    cfg = find_test_config()
    jsonl = os.path.join(out, 'mqtt.jsonl')
    if os.path.exists(jsonl):
        os.remove(jsonl)
    print(f'== e2e talker test | config {cfg} | logs in {out}')
    talker_log = os.path.join(out, 'talker.log')

    with procs.ProcessGroup() as group:                 # always stops everything (also on Ctrl+C)
        group.start('mqtt_monitor', ['ros2', 'run', PKG, 'mqtt_monitor', '--jsonl', jsonl, '--hide', 'visualization'],
                    os.path.join(out, 'monitor.log'))
        time.sleep(1.0)
        group.start('mock_agv', ['ros2', 'run', PKG, 'mock_agv', '--config', cfg,
                                 '--robots', 'limo1,limo2,hiwonder1,hiwonder2,turtlebot1'], os.path.join(out, 'agv.log'))
        group.start('talker', ['ros2', 'run', PKG, 'talker', '--ros-args', '-p', f'config:={cfg}'], talker_log)
        ok_start = procs.wait_for_line(talker_log, 'MQTT: connected', 20)
        print(f"  talker {'up' if ok_start else 'DID NOT CONNECT'}")

        scen_cmd = ['ros2', 'run', PKG, 'mock_rmf', 'scenario'] + (['--quick'] if args.quick else [])
        proc = group.start('mock_rmf', scen_cmd, os.path.join(out, 'scenario.log'))
        try:
            proc.wait(240)
        except subprocess.TimeoutExpired:
            print('  scenario timed out')
        scen_rc = proc.returncode if proc.returncode is not None else 1
        group.stop('mock_rmf')
        print(open(os.path.join(out, 'scenario.log')).read().rstrip())
        time.sleep(1.0)
        group.stop_all()                                # talker, robots, monitor (reverse order)

    print('== MQTT traffic checks')
    checks = analyse(jsonl, talker_log, args.quick)
    for name, ok, detail in checks:
        print(f"  {'PASS' if ok else 'FAIL'}  {name}{'  - ' + str(detail) if detail not in ('', None) else ''}")
    all_ok = scen_rc == 0 and ok_start and all(ok for _, ok, _ in checks)
    n_ok = sum(ok for _, ok, _ in checks)
    print(f"== RESULT: {'ALL PASSED' if all_ok else 'FAILED'} (scenario exit {scen_rc}, "
          f'traffic checks {n_ok}/{len(checks)}) | logs: {out}')
    return 0 if all_ok else 1


if __name__ == '__main__':
    sys.exit(main())
