#!/usr/bin/env python3
"""Fake VDA 5050 robots on MQTT (no ROS) - stands in for the robot side while it does not exist.

Behaves like the robot-side connector (InOrbit vda5050_controller.py) for the subset we use:
  order          accept when idle; reject (orderUpdateError, WARNING) when another order runs;
                 drive node to node at --speed; run node actions (pick/drop) on arrival
  instantActions cancelOrder (noOrderToCancel if idle), initPosition, stateRequest
  publishes      connection (retained, Last Will CONNECTIONBROKEN), state (1 Hz + on events),
                 visualization (5 Hz)
Test hooks:
  goal x >= --unreachable-x  -> navigation fails with a FATAL noRouteError after ~0.5 s
  goal x == --ignore-x       -> the order is silently ignored (never accepted)
  pick when already loaded / drop when empty -> action FAILED (same rule as limo2's jack_state)

  ros2 run fleet_vda5050_bridge mock_agv [--config bridge.yaml] [--robots limo1,limo2] [--speed 1.0]
"""

import argparse
import copy
import math
import signal
import threading
import time

from fleet_vda5050_bridge import config as config_mod
from fleet_vda5050_bridge.mqtt_link import MqttLink
from fleet_vda5050_bridge.vda5050 import protocol as p
from fleet_vda5050_bridge.vda5050.messages import normalize_angle

# docks = Nav2 AMCL initial poses (FLEET_KNOWLEDGE_BASE.md section 7)
DOCKS = {'limo1': (0.0, 2.90, math.pi), 'limo2': (0.0, 3.75, math.pi), 'hiwonder1': (0.0, 4.60, math.pi),
         'hiwonder2': (0.0, 5.40, -math.pi / 2), 'turtlebot1': (0.0, 6.25, math.pi)}
ACTIVE = ('WAITING', 'INITIALIZING', 'RUNNING', 'PAUSED')


class Log:
    def __init__(self, name, quiet=False):
        self.name, self.quiet = name, quiet

    def info(self, s):
        if not self.quiet:
            print(f'[mock_agv {self.name}] {s}', flush=True)

    def warning(self, s):
        print(f'[mock_agv {self.name}] WARN {s}', flush=True)

    error = warning


class FakeAgv:
    def __init__(self, rc, bcfg, args):
        self.rc, self.args, self.bcfg = rc, args, bcfg
        self.log = Log(rc.name, args.quiet)
        self.header = p.HeaderFactory(rc.manufacturer, rc.serial_number, bcfg.version)
        self.lock = threading.RLock()
        x, y, th = DOCKS.get(rc.name, (0.0, 0.0, 0.0))
        self.pose = [x, y, th]
        self.vel = [0.0, 0.0, 0.0]
        self.order = None                 # accepted order dict
        self.route = []                   # remaining (edge, node) pairs to drive
        self.pending_actions = []         # node actions still to run at the current node
        self.running_action = None        # (action, finish_time)
        self.fail_at = None               # time at which the current navigation fails
        self.st = {
            'orderId': '', 'orderUpdateId': 0, 'lastNodeId': '', 'lastNodeSequenceId': 0,
            'nodeStates': [], 'edgeStates': [], 'driving': False, 'paused': False,
            'newBaseRequest': False, 'actionStates': [], 'operatingMode': 'AUTOMATIC',
            'errors': [], 'information': [], 'loads': [],
            'batteryState': {'batteryCharge': 80.0, 'charging': False},
            'safetyState': {'eStop': 'NONE', 'fieldViolation': False},
        }
        self.charge = args.start_charge
        conn = rc.topic(p.CONNECTION, bcfg.interface_name)
        self.mqtt = MqttLink(bcfg.mqtt_host, bcfg.mqtt_port, f'mock_agv_{rc.name}', bcfg.mqtt_keepalive_s,
                             logger=self.log,
                             will=(conn, self._connection('CONNECTIONBROKEN'), 1, True),
                             birth=[(conn, lambda: self._connection('ONLINE'), 1, True)])
        self.mqtt.subscribe(rc.topic(p.ORDER, bcfg.interface_name), self._on_order)
        self.mqtt.subscribe(rc.topic(p.INSTANT_ACTIONS, bcfg.interface_name), self._on_instant)
        self._dirty = True
        self._last_state = 0.0
        self._last_vis = 0.0

    # ------------------------------------------------------------------ messages
    def _connection(self, state):
        h = self.header.make(p.CONNECTION)
        h['connectionState'] = state
        return h

    def _agv_position(self):
        return {'x': self.pose[0], 'y': self.pose[1], 'theta': normalize_angle(self.pose[2]),
                'mapId': self.bcfg.map_id, 'positionInitialized': True, 'localizationScore': self.args.score}

    def _battery(self):
        b = {'batteryCharge': round(self.charge, 2), 'charging': False}
        if self.rc.battery is not None and not self.args.charge_only:     # batteryVoltage is optional in VDA 5050
            b['batteryVoltage'] = round(self.rc.battery.volts_from_charge(self.charge), 3)
        return b

    def _information(self):
        info = [{'infoType': 'amclCovariance', 'infoLevel': 'DEBUG',
                 'infoReferences': [{'referenceKey': 'cov_xx', 'referenceValue': '0.03'},
                                    {'referenceKey': 'cov_yy', 'referenceValue': '0.03'},
                                    {'referenceKey': 'cov_yawyaw', 'referenceValue': '0.01'}]}]
        if self.rc.jack is not None:                   # same strings as limo2's /limo2/jack_state
            running = self.running_action[0]['actionType'] if self.running_action else None
            jack = {'pick': 'MOVING_UP', 'drop': 'MOVING_DOWN'}.get(running, '1' if self.st['loads'] else '0')
            info.append({'infoType': 'jackState', 'infoLevel': 'INFO', 'infoDescription': jack})
        return info

    def publish_state(self):
        with self.lock:
            msg = self.header.make(p.STATE)
            msg.update(copy.deepcopy(self.st))
            msg['batteryState'] = self._battery()
            msg['information'] = self._information()
            msg['agvPosition'] = self._agv_position()
            msg['velocity'] = {'vx': self.vel[0], 'vy': self.vel[1], 'omega': self.vel[2]}
            self._dirty = False
        self.mqtt.publish_json(self.rc.topic(p.STATE, self.bcfg.interface_name), msg)

    def publish_vis(self):
        with self.lock:
            msg = self.header.make(p.VISUALIZATION)
            msg['agvPosition'] = self._agv_position()
            msg['velocity'] = {'vx': self.vel[0], 'vy': self.vel[1], 'omega': self.vel[2]}
        self.mqtt.publish_json(self.rc.topic(p.VISUALIZATION, self.bcfg.interface_name), msg)

    # ------------------------------------------------------------------ helpers
    def _idle(self):
        return (not self.st['nodeStates'] and not self.st['edgeStates']
                and not any(a['actionStatus'] in ACTIVE and a['actionType'] in ('pick', 'drop')
                            for a in self.st['actionStates']))

    def _set_action(self, action_id, status, result=None):
        for a in self.st['actionStates']:
            if a['actionId'] == action_id:
                a['actionStatus'] = status
                if result is not None:
                    a['resultDescription'] = result
        self._dirty = True

    def _error(self, etype, level, desc, refs):
        return {'errorType': etype, 'errorLevel': level, 'errorDescription': desc,
                'errorReferences': [{'referenceKey': k, 'referenceValue': v} for k, v in refs]}

    # ------------------------------------------------------------------ order
    def _on_order(self, _topic, o, _raw):
        if not isinstance(o, dict):
            return
        with self.lock:
            oid = o.get('orderId')
            if self.order is not None and oid == self.order['orderId']:
                return                                    # same order again: ignore
            nodes = sorted(o.get('nodes', []), key=lambda n: n['sequenceId'])
            goal = nodes[-1]['nodePosition'] if nodes else {}
            if abs(goal.get('x', 0.0) - self.args.ignore_x) < 1e-6:
                self.log.info(f'order {oid}: IGNORED (test hook)')
                return
            if not self._idle():
                self.st['errors'].append(self._error(
                    'orderUpdateError', 'WARNING', f'order {oid} rejected: another order is running',
                    [('orderId', oid), ('orderUpdateId', str(o.get('orderUpdateId', 0)))]))
                self.log.info(f'order {oid}: REJECTED (busy)')
                self._dirty = True
                return
            self.order = o
            self.st['errors'] = [e for e in self.st['errors'] if e['errorLevel'] != 'FATAL'
                                 and e['errorType'] not in ('orderUpdateError', 'validationError', 'noRouteError')]
            self.st['orderId'], self.st['orderUpdateId'] = oid, o.get('orderUpdateId', 0)
            self.st['actionStates'] = [
                {'actionId': a['actionId'], 'actionType': a['actionType'], 'actionStatus': 'WAITING'}
                for n in nodes for a in n.get('actions', [])]
            self.st['nodeStates'] = [{'nodeId': n['nodeId'], 'sequenceId': n['sequenceId'],
                                      'released': n['released'], 'nodePosition': n['nodePosition']}
                                     for n in nodes[1:]]
            self.st['edgeStates'] = [{'edgeId': e['edgeId'], 'sequenceId': e['sequenceId'],
                                      'released': e['released']} for e in o.get('edges', [])]
            by_end = {e['endNodeId']: e for e in o.get('edges', [])}
            self.route = [(by_end.get(n['nodeId']), n) for n in nodes[1:]]
            self.fail_at = (time.monotonic() + 0.5) if goal.get('x', 0.0) >= self.args.unreachable_x else None
            self.log.info(f'order {oid}: ACCEPTED, {len(nodes)} node(s)')
            self._arrive(nodes[0])

    def _arrive(self, n):
        self.st['lastNodeId'], self.st['lastNodeSequenceId'] = n['nodeId'], n['sequenceId']
        self.st['nodeStates'] = [s for s in self.st['nodeStates'] if s['sequenceId'] != n['sequenceId']]
        self.st['edgeStates'] = [s for s in self.st['edgeStates'] if s['sequenceId'] != n['sequenceId'] - 1]
        self.pending_actions = list(n.get('actions', []))
        self._dirty = True

    # ------------------------------------------------------------------ instant actions
    def _on_instant(self, _topic, msg, _raw):
        if not isinstance(msg, dict):
            return
        with self.lock:
            for a in msg.get('actions', []):
                aid, at = a['actionId'], a['actionType']
                self.st['actionStates'].append({'actionId': aid, 'actionType': at, 'actionStatus': 'RUNNING'})
                params = {kv['key']: kv['value'] for kv in a.get('actionParameters', [])}
                if at == 'cancelOrder':
                    if self._idle():
                        self._set_action(aid, 'FAILED', 'no order to cancel')
                        self.st['errors'].append(self._error('noOrderToCancel', 'WARNING',
                                                             'There is no active order running.',
                                                             [('actionId', aid)]))
                        self.log.info('cancelOrder: nothing to cancel')
                    else:
                        for s in self.st['actionStates']:
                            if s['actionStatus'] in ACTIVE and s['actionType'] in ('pick', 'drop'):
                                s['actionStatus'], s['resultDescription'] = 'FAILED', 'cancelled'
                        self.st['nodeStates'], self.st['edgeStates'] = [], []
                        self.route, self.pending_actions, self.running_action = [], [], None
                        self.st['driving'], self.vel = False, [0.0, 0.0, 0.0]
                        self._set_action(aid, 'FINISHED', 'order cancelled')
                        self.log.info('cancelOrder: order cancelled, robot stopped')
                elif at == 'initPosition':
                    self.pose = [float(params['x']), float(params['y']), float(params['theta'])]
                    self._set_action(aid, 'FINISHED', 'pose set')
                    self.log.info(f'initPosition -> ({self.pose[0]:.2f}, {self.pose[1]:.2f}, '
                                  f'{math.degrees(self.pose[2]):.0f} deg)')
                elif at == 'stateRequest':
                    self._set_action(aid, 'FINISHED')
                else:
                    self._set_action(aid, 'FAILED', f'unsupported instant action {at}')
                self._dirty = True

    # ------------------------------------------------------------------ simulation tick
    def tick(self, dt):
        now = time.monotonic()
        with self.lock:
            # node actions (HARD: one after the other, robot stands still)
            if self.running_action is not None:
                a, t_end = self.running_action
                if now >= t_end:
                    loads = self.st['loads']
                    if a['actionType'] == 'pick' and loads:
                        self._set_action(a['actionId'], 'FAILED', 'already carrying a load')
                    elif a['actionType'] == 'drop' and not loads:
                        self._set_action(a['actionId'], 'FAILED', 'nothing to drop')
                    else:
                        if a['actionType'] == 'pick':
                            params = {kv['key']: kv['value'] for kv in a.get('actionParameters', [])}
                            self.st['loads'] = [{'loadType': params.get('loadType', 'pallet'),
                                                 'loadPosition': params.get('lhd', 'jack')}]
                        else:
                            self.st['loads'] = []
                        self._set_action(a['actionId'], 'FINISHED',
                                         f"{'UP' if a['actionType'] == 'pick' else 'DOWN'} done (simulated)")
                    self.running_action = None
                return
            if self.pending_actions:
                a = self.pending_actions.pop(0)
                self._set_action(a['actionId'], 'RUNNING')
                self.running_action = (a, now + self.args.action_time)
                return
            # driving
            if not self.route:
                if self.st['driving']:
                    self.st['driving'], self.vel, self._dirty = False, [0.0, 0.0, 0.0], True
                return
            if self.fail_at is not None and now >= self.fail_at:
                _e, n = self.route[0]
                self.st['errors'].append(self._error('noRouteError', 'FATAL', 'Failed to reach current node.',
                                                     [('nodeId', n['nodeId'])]))
                self.route, self.st['driving'], self.vel = [], False, [0.0, 0.0, 0.0]
                self.fail_at = None
                self.log.info(f'navigation FAILED (test hook) before {n["nodeId"]}')
                self._dirty = True
                return
            edge, n = self.route[0]
            tx, ty = n['nodePosition']['x'], n['nodePosition']['y']
            dx, dy = tx - self.pose[0], ty - self.pose[1]
            dist = math.hypot(dx, dy)
            v = self.args.speed
            if edge is not None and edge.get('maxSpeed'):
                v = min(v, edge['maxSpeed'] * self.args.speed_scale)
            if not self.st['driving']:
                self.st['driving'], self._dirty = True, True
            step = v * dt
            self.charge = max(0.0, self.charge - 0.02 * dt)          # slow drain while driving
            if dist <= step:
                self.pose[0], self.pose[1] = tx, ty
                if 'theta' in n['nodePosition']:
                    self.pose[2] = n['nodePosition']['theta']
                self.route.pop(0)
                self._arrive(n)
                self.log.info(f'reached {n["nodeId"]}')
            else:
                self.pose[2] = math.atan2(dy, dx)
                self.pose[0] += dx / dist * step
                self.pose[1] += dy / dist * step
                self.vel = [v, 0.0, 0.0]
        # (publishing happens in the main loop)

    def inject_bad(self):
        """Messages a strict VDA 5050 receiver must DROP (test hook --inject-bad)."""
        t = self.rc.topic(p.STATE, self.bcfg.interface_name)
        good = self.header.make(p.STATE)          # (consumes a headerId - the receiver sees a gap, fine)
        good.update(copy.deepcopy(self.st))
        good['batteryState'] = self._battery()
        good['agvPosition'] = self._agv_position()
        bad1 = copy.deepcopy(good)
        del bad1['batteryState']                                  # required field missing -> schema
        bad1['agvPosition'] = dict(good['agvPosition'], x=99.0, y=99.0)
        bad2 = copy.deepcopy(good)
        bad2['serialNumber'] = 'impostor'                         # identity != topic
        bad2['agvPosition'] = dict(good['agvPosition'], x=88.0, y=88.0)
        bad3 = copy.deepcopy(good)
        bad3['version'] = '1.1.0'                                 # wrong major version
        bad3['agvPosition'] = dict(good['agvPosition'], x=77.0, y=77.0)
        for b in (bad1, bad2, bad3):
            self.mqtt.publish_json(t, b)
        self.mqtt.client.publish(t, b'this is not json')           # not JSON at all

    def maybe_publish(self):
        now = time.monotonic()
        if self.args.inject_bad and now - getattr(self, '_last_bad', 0.0) >= 2.0:
            self._last_bad = now
            self.inject_bad()
        if now - self._last_vis >= 0.2:
            self._last_vis = now
            self.publish_vis()
        if self._dirty or now - self._last_state >= 1.0:
            self._last_state = now
            self.publish_state()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=None, help='bridge.yaml (default: installed one)')
    ap.add_argument('--robots', default='', help='comma list (default: all robots in the config)')
    ap.add_argument('--speed', type=float, default=1.0, help='simulated driving speed [m/s]')
    ap.add_argument('--speed-scale', type=float, default=4.0,
                    help='edge maxSpeed is multiplied by this (makes tests fast)')
    ap.add_argument('--action-time', type=float, default=0.8, help='pick/drop duration [s]')
    ap.add_argument('--unreachable-x', type=float, default=50.0, help='goals with x >= this fail')
    ap.add_argument('--ignore-x', type=float, default=-99.0, help='goals with exactly this x are ignored')
    ap.add_argument('--start-charge', type=float, default=80.0, help='initial batteryCharge [%%]')
    ap.add_argument('--score', type=float, default=0.97, help='localizationScore reported')
    ap.add_argument('--charge-only', action='store_true', help='omit the optional batteryVoltage')
    ap.add_argument('--inject-bad', action='store_true',
                    help='every 2 s also send invalid / impostor / wrong-version / non-JSON states')
    ap.add_argument('--quiet', action='store_true')
    args = ap.parse_args(argv)

    bcfg = config_mod.load(args.config)
    names = [n for n in args.robots.split(',') if n] or list(bcfg.robots)
    agvs = [FakeAgv(bcfg.robots[n], bcfg, args) for n in names]
    for a in agvs:
        a.mqtt.start()
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    print(f'[mock_agv] simulating {", ".join(names)} on {bcfg.mqtt_host}:{bcfg.mqtt_port}', flush=True)
    dt = 0.05
    while not stop.is_set():
        for a in agvs:
            a.tick(dt)
            if a.mqtt.connected:
                a.maybe_publish()
        time.sleep(dt)
    for a in agvs:                                         # graceful: OFFLINE, no Last Will
        a.mqtt.stop(goodbye=[(a.rc.topic(p.CONNECTION, bcfg.interface_name), a._connection('OFFLINE'), 1, True)])
    print('[mock_agv] stopped', flush=True)


if __name__ == '__main__':
    main()
