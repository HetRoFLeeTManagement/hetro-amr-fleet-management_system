"""Per-robot command logic of the laptop talker: RMF/dashboard command -> VDA 5050 message -> MQTT,
then follow the robot's `state` replies until the command is finished. No ROS imports (the ROS
node in talker_node.py only adapts action/service/topic calls to these methods).

Concurrency model (one RobotTalker per robot):
  * `gen` counts navigation commands. A newer goal bumps it; an older goal that sees a different
    gen stops following its order (it was preempted, like a Nav2 goal replaced by a new one).
  * `cmd_lock` serialises the "make the robot idle, then send a new order" sequence, so two
    commands can never interleave their orders on the wire.
  * VDA 5050 forbids replacing a running order with a different orderId (spec 6.6.2), so a new
    order is always preceded by cancelOrder when the robot is not idle.
  * "Not idle" includes an order we sent a moment ago that the robot's state does not show yet
    (RMF often replaces a goal within 20 ms): we wait until the robot reports it (accepted or
    rejected) before deciding - otherwise the new order arrives while the old one runs and is rejected.
  * RMF re-sends the same goal (same place, heading within a few degrees) when it replans; if that
    goal's order is still running it is kept - no stop / cancel / resend on the robot.
"""

import math
import threading
import time

from .vda5050 import messages as m
from .vda5050 import protocol as p
from .vda5050 import state_eval as ev


SAME_GOAL_XY = 0.02                    # [m]   a new goal this close to the running order's goal ...
SAME_GOAL_YAW = math.radians(3.0)      # [rad] ... and heading = the same goal (order kept)


def _same_goal(a, b) -> bool:
    if a is None or b is None:
        return False
    dyaw = math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2]))
    return math.hypot(a[0] - b[0], a[1] - b[1]) <= SAME_GOAL_XY and abs(dyaw) <= SAME_GOAL_YAW


class CommandError(Exception):
    """A command that could not be sent (robot offline, unknown pose, busy, ...)."""


class RobotTalker:
    def __init__(self, robot_cfg, bridge_cfg, link, mqtt, logger, clock=time.monotonic):
        self.cfg = robot_cfg
        self.bcfg = bridge_cfg
        self.link = link
        self.mqtt = mqtt
        self.log = logger
        self._clock = clock
        self.header = p.HeaderFactory(robot_cfg.manufacturer, robot_cfg.serial_number, bridge_cfg.version)
        self.cmd_lock = threading.Lock()
        self._gen_lock = threading.Lock()
        self._gen = 0
        self._sent = None      # (order_id, goal_node_id, baseline, goal or None) of the last order sent
        self.tracer = None     # trace.Tracer (talker_node sets it): developer view of ROS -> VDA 5050 JSON
        self.cause = []        # ROS input behind the next MQTT messages (trace display only)

    # ------------------------------------------------------------------ helpers
    @property
    def name(self):
        return self.cfg.name

    def next_gen(self) -> int:
        with self._gen_lock:
            self._gen += 1
            return self._gen

    def gen(self) -> int:
        with self._gen_lock:
            return self._gen

    def publish(self, subtopic: str, msg: dict) -> bool:
        topic = self.cfg.topic(subtopic, self.bcfg.interface_name)
        ok = self.mqtt.publish_json(topic, msg, qos=p.QOS[subtopic]) is not None
        if ok and self.tracer is not None and self.tracer.due(f'{self.name}/{subtopic}', subtopic):
            self.tracer.emit('out', self.name, subtopic, topic, msg, list(self.cause))
        if ok:
            self.log.info(f'[{self.name}] -> {topic} {_summary(subtopic, msg)}')
        return ok

    def require_ready(self):
        """(x, y, theta) of the robot now, or CommandError."""
        if not self.mqtt.connected:
            raise CommandError('MQTT broker not connected')
        online, why = self.link.online()
        if not online:
            raise CommandError(why)
        pose = self.link.pose()
        if pose is None:
            raise CommandError(f'{self.name} has not reported a localized position (agvPosition)')
        return pose[0], pose[1], pose[2]

    def _wait(self, check, timeout: float, stop=None):
        """Call check() whenever the robot reports something new, until it returns a non-None
        value, `stop()` becomes true or `timeout` passes. Returns check()'s value or None."""
        deadline = self._clock() + timeout
        seq = self.link.seq()
        while True:
            r = check()
            if r is not None:
                return r
            if stop is not None and stop():
                return None
            left = deadline - self._clock()
            if left <= 0:
                return None
            seq = self.link.wait_update(seq, min(left, 0.1))

    # ------------------------------------------------------------------ cancel / idle
    def send_cancel(self, reason: str):
        """cancelOrder and wait for the robot to confirm (or report that nothing was running).
        Returns (ok, detail)."""
        action_id = m.new_id(f'{self.name}-cancel')
        if not self.publish(p.INSTANT_ACTIONS, m.cancel_order(self.header, action_id)):
            return False, 'cancelOrder could not be published (MQTT down)'
        self._sent = None          # that order is over: never 'keep' it for a re-sent goal (live bug 2026-10-14)
        self.log.info(f'[{self.name}] cancelOrder {action_id}: {reason}')

        def done():
            st = self.link.state()
            status, detail = ev.cancel_outcome(st, action_id)
            if status in (ev.SUCCEEDED, ev.FAILED):
                return status == ev.SUCCEEDED, detail
            return None
        r = self._wait(done, self.bcfg.cancel_s)
        if r is None:
            if ev.is_idle(self.link.state(), (action_id,)):
                return True, 'robot idle (cancel confirmation not seen)'
            return False, f'cancelOrder not confirmed within {self.bcfg.cancel_s:.0f} s'
        return r

    def _wait_order_known(self):
        """Wait until the robot's state shows the last order we sent (accepted or rejected)."""
        if self._sent is None:
            return
        oid, goal_node, baseline, _ = self._sent

        def known():
            status, _ = ev.nav_outcome(self.link.state(), oid, goal_node, baseline)
            return None if status == ev.PENDING else True
        if self._wait(known, self.bcfg.order_accept_s) is None:
            self.log.warning(f'[{self.name}] order {oid} not seen in the robot state within '
                             f'{self.bcfg.order_accept_s:.0f} s - deciding on the last state')

    def ensure_idle(self, reason: str):
        self._wait_order_known()
        st = self.link.state()
        if ev.is_idle(st):
            return True, 'idle'
        return self.send_cancel(reason)

    # ------------------------------------------------------------------ navigation (Nav2 goal)
    def start_navigation(self, goal, gen: int):
        """Send one RMF leg as an order. goal = (x, y, yaw) in map.
        Returns (order_id, goal_node_id, error_baseline). Raises CommandError."""
        with self.cmd_lock:
            if gen != self.gen():
                raise CommandError('superseded by a newer goal before it was sent')
            self.require_ready()
            if self._sent is not None and _same_goal(self._sent[3], goal):
                status, _ = self.nav_status(*self._sent[:3])
                st = self.link.state() or {}
                still_driving = st.get('orderId') == self._sent[0] and bool(st.get('nodeStates'))
                if status == ev.PENDING or (status == ev.RUNNING and still_driving):
                    self.log.info(f'[{self.name}] same goal as running order {self._sent[0]} - kept')
                    return self._sent[:3]
            ok, detail = self.ensure_idle('new goal replaces the running order')
            if not ok:
                raise CommandError(f'robot could not be made idle: {detail}')
            if gen != self.gen():
                raise CommandError('superseded by a newer goal before it was sent')
            start = self.require_ready()            # pose after a possible cancel/stop
            order_id = m.new_id(self.name)
            order = m.navigation_order(
                self.header, order_id, start, goal, self.bcfg.map_id, self.cfg.max_speed,
                self.cfg.allowed_deviation_xy, self.cfg.allowed_deviation_theta)
            baseline = self.link.error_baseline()
            if not self.publish(p.ORDER, order):
                raise CommandError('order could not be published (MQTT down)')
            self._sent = (order_id, m.goal_node_id(order_id), baseline, tuple(goal))
            return order_id, m.goal_node_id(order_id), baseline

    def nav_status(self, order_id, goal_node_id, baseline):
        return ev.nav_outcome(self.link.state(), order_id, goal_node_id, baseline)

    def follow_navigation(self, order_id, goal_node_id, baseline, gen, is_cancel_requested=None,
                          feedback=None):
        """Block until the order ends. Returns one of
           ('SUCCEEDED'|'FAILED'|'CANCELED'|'PREEMPTED', detail)."""
        t0 = self._clock()
        last_fb = 0.0
        seq = self.link.seq()
        while True:
            if is_cancel_requested is not None and is_cancel_requested():
                ok, detail = self.send_cancel('goal cancelled by the client')
                return 'CANCELED', detail if ok else f'cancel not confirmed: {detail}'
            if gen != self.gen():
                return 'PREEMPTED', 'replaced by a newer goal'
            online, why = self.link.online()
            if not online:
                return 'FAILED', f'robot link lost: {why}'
            status, detail = self.nav_status(order_id, goal_node_id, baseline)
            if status == ev.SUCCEEDED:
                return 'SUCCEEDED', detail
            if status == ev.FAILED:
                # A FATAL error keeps the robot's order blocked until cancelOrder (VDA 5050 /
                # InOrbit controller) - clear it so the next goal is accepted.
                self.send_cancel(f'clearing failed order: {detail}')
                return 'FAILED', detail
            if status == ev.PENDING and self._clock() - t0 > self.bcfg.order_accept_s:
                self.send_cancel('order not accepted in time')
                return 'FAILED', f'robot did not accept the order within {self.bcfg.order_accept_s:.0f} s ({detail})'
            if feedback is not None and self._clock() - last_fb >= 0.5:
                last_fb = self._clock()
                feedback(self.link.pose())
            seq = self.link.wait_update(seq, 0.1)

    # ------------------------------------------------------------------ pick / drop (limo2 jack)
    def run_load_action(self, action_type: str):
        """pick (jack up) / drop (jack down) as a one-node order at the current position.
        Blocks until the robot reports FINISHED/FAILED or action_s passes. Returns (ok, detail)."""
        if self.cfg.jack is None:
            return False, f'{self.name} has no load handling device configured'
        with self.cmd_lock:
            try:
                here = self.require_ready()
            except CommandError as e:
                return False, str(e)
            if not ev.is_idle(self.link.state()):
                return False, f'{self.name} is busy (an order is still running) - {action_type} refused'
            order_id = m.new_id(f'{self.name}-{action_type}')
            action_id = m.new_id(action_type)
            params = {'loadType': self.cfg.jack.load_type, 'lhd': self.cfg.jack.lhd}
            baseline = self.link.error_baseline()
            order = m.action_order(self.header, order_id, here, self.bcfg.map_id, action_type,
                                   action_id, params)
            if not self.publish(p.ORDER, order):
                return False, 'order could not be published (MQTT down)'
            self._sent = (order_id, '', baseline, None)

        def done():
            online, why = self.link.online()
            if not online:
                return False, f'robot link lost: {why}'
            status, detail = ev.action_outcome(self.link.state(), order_id, action_id, baseline)
            if status == ev.SUCCEEDED:
                return True, detail
            if status == ev.FAILED:
                return False, detail
            return None
        r = self._wait(done, self.bcfg.action_s)
        if r is None:
            self.send_cancel(f'{action_type} did not finish in time')
            return False, f'{action_type} not finished within {self.bcfg.action_s:.0f} s'
        return r

    # ------------------------------------------------------------------ instant actions
    def init_position(self, x, y, theta):
        action_id = m.new_id(f'{self.name}-initpos')
        return self.publish(p.INSTANT_ACTIONS, m.init_position(
            self.header, action_id, x, y, theta, self.bcfg.map_id))

    def state_request(self):
        return self.publish(p.INSTANT_ACTIONS, m.state_request(self.header, m.new_id(f'{self.name}-sr')))


def _summary(subtopic, msg):
    if subtopic == p.ORDER:
        acts = [a['actionType'] for n in msg['nodes'] for a in n['actions']]
        g = msg['nodes'][-1]['nodePosition']
        return (f"order {msg['orderId']}: {len(msg['nodes'])} node(s), goal ({g['x']:.2f}, {g['y']:.2f}"
                f"{', %.0f deg' % math.degrees(g['theta']) if 'theta' in g else ''})"
                f"{' actions ' + ','.join(acts) if acts else ''}")
    if subtopic == p.INSTANT_ACTIONS:
        return 'instantActions ' + ','.join(a['actionType'] for a in msg['actions'])
    return subtopic
