"""Robot-side VDA 5050 logic (the AGV role) - no ROS, no MQTT. The ROS node (robot_node.py) feeds it messages and
gives it an `io` object to drive the real robot; it hands back `state` / `visualization` dicts to publish.

Behaviour (VDA 5050 v2.0.0, same as the laptop was tested against - tools/mock_agv.py in the laptop package):
  order           accept only when idle (else WARNING orderUpdateError naming the orderId); first node = where the
                  robot is; drive node to node with Nav2 (io.navigate); run node actions on arrival (pick/drop = jack);
                  Nav2 abort -> FATAL noRouteError (order stays until cancelOrder); same orderId+updateId -> ignored
  instantActions  cancelOrder (noOrderToCancel WARNING when idle), initPosition, stateRequest; others FAILED
  state           every field the laptop listener / talker reads (TOPICS_AND_DATA_MAPPING / KT README section 7)

`io` must provide:
  navigate(x, y, theta, done_cb)   done_cb(status: 'SUCCEEDED'|'FAILED'|'CANCELED', text)
  cancel_navigation(on_stopped)    on_stopped() once Nav2 has really ended the goal (may be called at once)
  jack(action_type, done_cb)       action_type 'pick'|'drop'; done_cb(ok: bool, text)   (only if a jack is configured)
  init_pose(x, y, theta)
  pose()        -> (x, y, theta, initialized: bool) or None
  localization_score() -> float 0..1 or None
  amcl_cov()    -> (cov_xx, cov_yy, cov_yawyaw) or None
  velocity()    -> (vx, vy, omega) or None
  battery()     -> (volts or None, charging: bool) or None
  jack_state()  -> '0'|'1'|'MOVING_UP'|... or None
"""

import math
import threading
import time

from .vda5050 import protocol as p

ACTIVE = ('WAITING', 'INITIALIZING', 'RUNNING', 'PAUSED')
INSTANT_KEEP = 3                      # finished instant-action states kept in `state` (newest). Was 10: they were
                                      # 60 % of every state message; the laptop reads each result within ms
MOVING_V, MOVING_W = 0.01, 0.02       # driving = |v| or |omega| above these (m/s, rad/s)
FREE_THETA = 3.0                      # allowedDeviationTheta >= this [rad] = heading unconstrained
STOP_TIMEOUT_S = 5.0                  # cancelOrder: longest wait for Nav2 to confirm the goal ended


def _norm(a):
    return math.atan2(math.sin(a), math.cos(a))


class Agv:
    def __init__(self, cfg, io, publish, log, clock=time.monotonic):
        """cfg: robot config (name, manufacturer, serial_number, map_id, battery range, jack or None).
        publish(subtopic, dict) sends a message; log has info()/warning()/error()."""
        self.cfg, self.io, self._publish, self.log, self._clock = cfg, io, publish, log, clock
        self.header = p.HeaderFactory(cfg.manufacturer, cfg.serial_number, cfg.version)
        self.lock = threading.RLock()
        self.order = None
        self.route = []                # remaining nodes to drive to, in order
        self.edges_by_end = {}
        self.pending = []              # actions of the current node still to run (HARD: one at a time)
        self.running = None            # action currently executing (dict)
        self.nav_token = 0             # identifies the Nav2 goal we are waiting for (stale callbacks ignored)
        self.navigating = False
        self.cancel_actions = []       # cancelOrder ids waiting for a running jack move / the Nav2 goal to end
        self.stopping_since = None     # cancelled Nav2 goal not ended yet: Nav2's bt_navigator aborts a goal that
                                       # arrives while it handles a cancel (terminate_all), so no new order until then
        self.instant_ids = []          # ids of instant actions (for pruning)
        self.st = {'orderId': '', 'orderUpdateId': 0, 'lastNodeId': '', 'lastNodeSequenceId': 0,
                   'nodeStates': [], 'edgeStates': [], 'actionStates': [], 'errors': [],
                   'paused': False, 'newBaseRequest': False, 'operatingMode': 'AUTOMATIC',
                   'safetyState': {'eStop': 'NONE', 'fieldViolation': False}}

    # ================================================================== helpers
    def _err(self, etype, level, desc, refs=()):
        return {'errorType': etype, 'errorLevel': level, 'errorDescription': desc,
                'errorReferences': [{'referenceKey': k, 'referenceValue': str(v)} for k, v in refs]}

    def _set_action(self, action_id, status, result=None):
        for a in self.st['actionStates']:
            if a['actionId'] == action_id:
                a['actionStatus'] = status
                if result:
                    a['resultDescription'] = str(result)[:200]

    def idle(self):
        with self.lock:
            return (not self.st['nodeStates'] and not self.st['edgeStates'] and self.running is None
                    and self.stopping_since is None
                    and not any(a['actionStatus'] in ACTIVE and a['actionId'] not in self.instant_ids
                                for a in self.st['actionStates']))

    def _prune_instant(self):
        done = [a for a in self.st['actionStates']
                if a['actionId'] in self.instant_ids and a['actionStatus'] in ('FINISHED', 'FAILED')]
        for a in done[:-INSTANT_KEEP]:
            self.st['actionStates'].remove(a)
            self.instant_ids.remove(a['actionId'])

    # ================================================================== order (MC -> AGV)
    def on_order(self, o):
        if not isinstance(o, dict):
            return
        with self.lock:
            if o.get('manufacturer') != self.cfg.manufacturer or o.get('serialNumber') != self.cfg.serial_number:
                self.log.warning(f"order for {o.get('manufacturer')}/{o.get('serialNumber')} ignored (not me)")
                return
            oid, upd = o.get('orderId'), int(o.get('orderUpdateId', 0))
            nodes = sorted(o.get('nodes') or [], key=lambda n: n.get('sequenceId', 0))
            if self.order is not None and oid == self.order['orderId']:
                if upd == self.st['orderUpdateId']:
                    return                                            # repeated message
                self._reject(o, 'orderUpdateError', 'order updates (stitching) are not supported')
                return
            if not nodes:
                self._reject(o, 'validationError', 'order has no nodes')
                return
            if any(n.get('nodePosition', {}).get('mapId') not in (None, self.cfg.map_id) for n in nodes):
                self._reject(o, 'validationError', f'mapId must be {self.cfg.map_id}')
                return
            if not self.idle():
                self._reject(o, 'orderUpdateError', 'another order is still running')
                return
            # ---- accept
            self.order = o
            self.st['errors'] = [e for e in self.st['errors'] if e['errorLevel'] != 'FATAL'
                                 and e['errorType'] not in ('orderUpdateError', 'validationError', 'noRouteError',
                                                            'noOrderToCancel')]
            self.st['orderId'], self.st['orderUpdateId'] = oid, upd
            # new order: old order's actions go, recent instant actions stay
            self.st['actionStates'] = [a for a in self.st['actionStates'] if a['actionId'] in self.instant_ids]
            self.st['actionStates'] += [{'actionId': a['actionId'], 'actionType': a['actionType'],
                                         'actionStatus': 'WAITING'}
                                        for n in nodes for a in n.get('actions') or []]
            released = [n for n in nodes[1:] if n.get('released', True)]
            self.st['nodeStates'] = [{'nodeId': n['nodeId'], 'sequenceId': n['sequenceId'], 'released': True,
                                      **({'nodePosition': n['nodePosition']} if 'nodePosition' in n else {})}
                                     for n in released]
            self.st['edgeStates'] = [{'edgeId': e['edgeId'], 'sequenceId': e['sequenceId'], 'released': True}
                                     for e in o.get('edges') or [] if e.get('released', True)]
            self.edges_by_end = {e['endNodeId']: e for e in o.get('edges') or []}
            self.route = released
            self.log.info(f'order {oid} ACCEPTED: {len(nodes)} node(s), '
                          f"{sum(len(n.get('actions') or []) for n in nodes)} action(s)")
            self._arrive(nodes[0])
        self.publish_state()

    def _reject(self, o, etype, why):
        oid = o.get('orderId')
        self.st['errors'].append(self._err(etype, 'WARNING', f'order {oid} rejected: {why}',
                                           [('orderId', oid), ('orderUpdateId', o.get('orderUpdateId', 0))]))
        self.log.warning(f'order {oid} REJECTED: {why}')
        self.publish_state()

    def _arrive(self, node):
        """Node reached (or the order's first node = here): report it, then run its actions / drive on."""
        self.st['lastNodeId'], self.st['lastNodeSequenceId'] = node['nodeId'], node['sequenceId']
        self.st['nodeStates'] = [s for s in self.st['nodeStates'] if s['sequenceId'] != node['sequenceId']]
        self.st['edgeStates'] = [s for s in self.st['edgeStates'] if s['sequenceId'] != node['sequenceId'] - 1]
        self.pending = list(node.get('actions') or [])
        self._step()

    def _step(self):
        """Run the next action of the current node, or drive to the next node, or finish."""
        if self.running is not None or self.navigating:
            return
        while self.pending:
            a = self.pending.pop(0)
            if a['actionType'] in ('pick', 'drop') and self.cfg.jack is not None:
                self.running = a
                self._set_action(a['actionId'], 'RUNNING')
                self.log.info(f"action {a['actionType']} ({a['actionId']}) RUNNING -> jack")
                aid, oid = a['actionId'], self.st['orderId']
                self.io.jack(a['actionType'], lambda ok, text, aid=aid, oid=oid: self._jack_done(oid, aid, ok, text))
                return
            self._set_action(a['actionId'], 'FAILED', f"action {a['actionType']} not supported by {self.cfg.name}")
            self.log.warning(f"action {a['actionType']} not supported -> FAILED")
        if self.route:
            node = self.route[0]
            pos = node.get('nodePosition') or {}
            if 'x' not in pos:
                self._fatal(node, 'node has no nodePosition')
                return
            th = pos.get('theta')
            # no theta, or allowedDeviationTheta >= FREE_THETA (e.g. hiwonder2 heading-lock: 3.1 rad) = heading is
            # free -> keep the current heading (same rule as the EIU tb3_vda5050_bridge 'unconstrained_theta_rad')
            if th is None or float(pos.get('allowedDeviationTheta', 0.0)) >= FREE_THETA:
                cur = self.io.pose()
                th = cur[2] if cur else (th if th is not None else 0.0)
            self.nav_token += 1
            tok = self.nav_token
            self.navigating = True
            self.log.info(f"driving to {node['nodeId']} ({pos['x']:.2f}, {pos['y']:.2f}, {math.degrees(th):.0f} deg)")
            self.io.navigate(float(pos['x']), float(pos['y']), _norm(float(th)),
                             lambda status, text, tok=tok, node=node: self._nav_done(tok, node, status, text))
            return
        self._maybe_finish_cancel()

    def _nav_done(self, tok, node, status, text):
        with self.lock:
            if tok != self.nav_token:
                return                                         # result of a cancelled / replaced goal
            self.navigating = False
            if status == 'SUCCEEDED':
                self.route.pop(0)
                self.log.info(f"reached {node['nodeId']}")
                self._arrive(node)
            elif status == 'CANCELED':
                # not by us (our own cancels bump nav_token, so they never get here): rmf_watchdog halting the robot
                # (FMS heartbeat lost) or another Nav2 client. Report it, or the order would wait forever.
                self._fatal(node, 'Nav2 goal cancelled outside the VDA 5050 node (rmf_watchdog halt or other client)')
            else:
                self._fatal(node, text or 'navigation failed')
        self.publish_state()

    def _fatal(self, node, text):
        self.navigating = False
        self.st['errors'].append(self._err('noRouteError', 'FATAL', f'Failed to reach {node["nodeId"]}: {text}',
                                           [('nodeId', node['nodeId'])]))
        self.log.error(f"navigation to {node['nodeId']} FAILED: {text} (order kept until cancelOrder)")

    def _jack_done(self, oid, aid, ok, text):
        with self.lock:
            if self.running is None or self.running['actionId'] != aid:
                return
            a = self.running
            self.running = None
            self._set_action(aid, 'FINISHED' if ok else 'FAILED', text)
            self.log.info(f"action {a['actionType']} {'FINISHED' if ok else 'FAILED'}: {text}")
            if not ok:
                self.pending = []                             # a failed HARD action stops the node's actions
            if self.cancel_actions:
                self._maybe_finish_cancel()
            elif oid == self.st['orderId']:
                self._step()
        self.publish_state()

    # ================================================================== instant actions (MC -> AGV)
    def on_instant_actions(self, msg):
        if not isinstance(msg, dict):
            return
        if msg.get('manufacturer') != self.cfg.manufacturer or msg.get('serialNumber') != self.cfg.serial_number:
            return
        for a in msg.get('actions') or []:
            aid, at = a.get('actionId'), a.get('actionType')
            params = {kv.get('key'): kv.get('value') for kv in a.get('actionParameters') or []}
            with self.lock:
                self.st['actionStates'].append({'actionId': aid, 'actionType': at, 'actionStatus': 'RUNNING'})
                self.instant_ids.append(aid)
                if at == 'cancelOrder':
                    self._cancel(aid)
                elif at == 'initPosition':
                    try:
                        x, y, th = float(params['x']), float(params['y']), float(params['theta'])
                        self.io.init_pose(x, y, _norm(th))
                        if params.get('lastNodeId'):
                            self.st['lastNodeId'] = str(params['lastNodeId'])
                        self._set_action(aid, 'FINISHED', f'pose set to ({x:.2f}, {y:.2f}, {math.degrees(th):.0f} deg)')
                        self.log.info(f'initPosition ({x:.2f}, {y:.2f}, {math.degrees(th):.0f} deg)')
                    except (KeyError, TypeError, ValueError) as e:
                        self._set_action(aid, 'FAILED', f'bad parameters: {e}')
                elif at == 'stateRequest':
                    self._set_action(aid, 'FINISHED')
                else:
                    self._set_action(aid, 'FAILED', f'instant action {at} not supported')
                    self.log.warning(f'instant action {at} not supported')
                self._prune_instant()
            self.publish_state()

    def _cancel(self, aid):
        if self.idle() and not self.st['nodeStates'] and not self.cancel_actions:
            self._set_action(aid, 'FAILED', 'no order to cancel')
            self.st['errors'].append(self._err('noOrderToCancel', 'WARNING', 'There is no active order running.',
                                               [('actionId', aid)]))
            self.log.info('cancelOrder: nothing to cancel')
            return
        self.log.info('cancelOrder: stopping')
        self.route, self.pending = [], []
        self.nav_token += 1                                     # ignore the cancelled goal's result
        self.cancel_actions.append(aid)
        if self.navigating:
            self.navigating = False
            self.stopping_since = self._clock()
            self.io.cancel_navigation(self._nav_stopped)
        for s in self.st['actionStates']:
            if s['actionStatus'] == 'WAITING' and s['actionId'] not in self.instant_ids:
                s['actionStatus'] = 'FAILED'
                s['resultDescription'] = 'order cancelled'
        self.st['nodeStates'], self.st['edgeStates'] = [], []
        self._maybe_finish_cancel()                             # a running jack move is never cut half way

    def _nav_stopped(self):
        with self.lock:
            if self.stopping_since is None:
                return
            self.log.info(f'cancelOrder: Nav2 goal ended after {self._clock() - self.stopping_since:.2f} s')
            self.stopping_since = None
            done = self._maybe_finish_cancel()
        if done:
            self.publish_state()

    def tick(self):
        """Called periodically (state timer): give up waiting for a Nav2 cancel confirmation that never comes."""
        with self.lock:
            if self.stopping_since is None or self._clock() - self.stopping_since < STOP_TIMEOUT_S:
                return
            self.log.warning(f'cancelOrder: Nav2 did not confirm the goal ended within {STOP_TIMEOUT_S:.0f} s')
            self.stopping_since = None
            self._maybe_finish_cancel()

    def _maybe_finish_cancel(self):
        if not self.cancel_actions or self.running is not None or self.stopping_since is not None:
            return False
        self._finish_cancel()
        return True

    def _finish_cancel(self):
        ids, self.cancel_actions = self.cancel_actions, []
        for aid in ids:
            self._set_action(aid, 'FINISHED', 'order cancelled')
        self.log.info('cancelOrder: FINISHED')

    # ================================================================== messages (AGV -> MC)
    def _agv_position(self):
        ps = self.io.pose()
        if ps is None:
            return None
        x, y, th, ok = ps
        # rounded: 0.1 mm / 0.0001 rad is far below what AMCL resolves, and halves the number text on the Wi-Fi
        ap = {'x': round(float(x), 4), 'y': round(float(y), 4), 'theta': round(_norm(float(th)), 4),
              'mapId': self.cfg.map_id, 'positionInitialized': bool(ok)}
        score = self.io.localization_score()
        if score is not None:
            ap['localizationScore'] = round(max(0.0, min(1.0, float(score))), 3)
        return ap

    def _velocity(self):
        v = self.io.velocity()
        return None if v is None else {'vx': round(float(v[0]), 3), 'vy': round(float(v[1]), 3),
                                       'omega': round(float(v[2]), 3)}

    def busy(self):
        """An order / action / cancel in progress, or the robot moving (also by hand): send visualization at full rate."""
        with self.lock:
            if self.navigating or self.running is not None or self.stopping_since is not None or self.st['nodeStates']:
                return True
        v = self.io.velocity()
        return v is not None and (math.hypot(v[0], v[1]) > MOVING_V or abs(v[2]) > MOVING_W)

    def build_visualization(self):
        msg = self.header.make(p.VISUALIZATION)
        ap, vel = self._agv_position(), self._velocity()
        if ap is not None:
            msg['agvPosition'] = ap
        if vel is not None:
            msg['velocity'] = vel
        return msg

    def build_state(self):
        with self.lock:
            msg = self.header.make(p.STATE)
            for k, v in self.st.items():
                msg[k] = [dict(x) for x in v] if isinstance(v, list) else (dict(v) if isinstance(v, dict) else v)
            vel = self._velocity()
            moving = vel is not None and (math.hypot(vel['vx'], vel['vy']) > MOVING_V or abs(vel['omega']) > MOVING_W)
            msg['driving'] = bool(moving or (self.navigating and vel is None))
            ap = self._agv_position()
            if ap is not None:
                msg['agvPosition'] = ap
            if vel is not None:
                msg['velocity'] = vel
            msg['batteryState'] = self._battery()
            info = []
            cov = self.io.amcl_cov()
            if cov is not None:
                info.append({'infoType': 'amclCovariance', 'infoLevel': 'DEBUG',
                             'infoReferences': [{'referenceKey': k, 'referenceValue': f'{v:.6g}'}
                                                for k, v in zip(('cov_xx', 'cov_yy', 'cov_yawyaw'), cov)]})
            if self.cfg.jack is not None:
                js = self.io.jack_state()
                if js is not None:
                    info.append({'infoType': 'jackState', 'infoLevel': 'INFO', 'infoDescription': js})
                    if js in ('0', '1'):
                        msg['loads'] = ([{'loadType': self.cfg.jack.load_type, 'loadPosition': self.cfg.jack.lhd}]
                                        if js == '1' else [])
            msg['information'] = info
            return msg

    def _battery(self):
        b = self.io.battery()
        volts, charging = (b if b is not None else (None, False))
        out = {'batteryCharge': 0.0, 'charging': bool(charging)}
        rng = self.cfg.battery
        if volts is not None and rng is not None:
            out['batteryCharge'] = round(max(0.0, min(100.0, (volts - rng.empty_v) / (rng.full_v - rng.empty_v) * 100.0)), 2)
            out['batteryVoltage'] = round(float(volts), 3)
        return out

    def publish_state(self):
        self._publish(p.STATE, self.build_state())

    def publish_visualization(self):
        self._publish(p.VISUALIZATION, self.build_visualization())

    def connection(self, state):
        msg = self.header.make(p.CONNECTION)
        msg['connectionState'] = state
        return msg
