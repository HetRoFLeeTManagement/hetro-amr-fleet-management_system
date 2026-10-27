#!/usr/bin/env python3
"""vda5050_talker - laptop side, direction laptop -> robots.

Serves, on the laptop's LOCAL ROS graph (CycloneDDS on 127.0.0.1, domain 0), exactly the robot
interfaces the RMF fleet adapters and the dashboard use today, and turns every call into VDA 5050
JSON on MQTT:

  ROS (laptop, per robot <r>)                         VDA 5050 / MQTT
  ---------------------------------------------------  ------------------------------------------------
  action  <prefix>/<r>/navigate_to_pose  (goal)       uagv/v2/<mfr>/<sn>/order           one-leg order
          ... cancel                                  uagv/v2/<mfr>/<sn>/instantActions  cancelOrder
  srv     <prefix>/limo2/jack_up | jack_down          uagv/v2/AgileX/limo2/order         pick | drop
  topic   <prefix>/<r>/initialpose                    uagv/v2/<mfr>/<sn>/instantActions  initPosition
  topic   <prefix>/<r>/goal_pose                      uagv/v2/<mfr>/<sn>/order           one-leg order
  topic   /rmf_fleet_heartbeat (frame_id = fleet)     fms/v1/heartbeat/<fleet>           (extension)

Results come back from the robot's uagv/.../state: the action result (SUCCEEDED / ABORTED /
CANCELED) and the service response are decided from it (vda5050/state_eval.py).
"""

import math
import threading

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from . import config as config_mod
from .mqtt_link import MqttLink
from .robot_link import RobotLink
from .talker import CommandError, RobotTalker
from .vda5050 import messages as m
from .vda5050 import protocol as p
from .trace import Tracer, ros_entry

NODE_NAME = 'vda5050_talker'


class TalkerNode(Node):
    def __init__(self):
        super().__init__(NODE_NAME)
        cfg_path = self.declare_parameter('config', '').value or config_mod.default_config_path()
        self.cfg = config_mod.load(cfg_path)
        prefix = self.declare_parameter('ros_prefix', '__from_config__').value
        if prefix != '__from_config__':
            self.cfg.ros_prefix = prefix
        self.get_logger().info(
            f'config {cfg_path}: {len(self.cfg.robots)} robots, ROS prefix "{self.cfg.ros_prefix}", '
            f'MQTT {self.cfg.mqtt_host}:{self.cfg.mqtt_port}')

        self.group = ReentrantCallbackGroup()
        self.links = {n: RobotLink(n, self.cfg.link_stale_s) for n in self.cfg.robots}
        self._hb_seq = {}
        self._hb_unknown = set()
        self._known_fleets = {r.fleet for r in self.cfg.robots.values()}

        # ---- MQTT: one connection for everything; our own presence on fms/v1/master/connection
        def master_conn(state):
            return {'state': state, 'clientId': self.cfg.mqtt_client_id, 'timestamp': p.iso_timestamp()}
        self._master_conn = master_conn
        self.mqtt = MqttLink(
            self.cfg.mqtt_host, self.cfg.mqtt_port, self.cfg.mqtt_client_id, self.cfg.mqtt_keepalive_s,
            self.cfg.mqtt_username, self.cfg.mqtt_password, logger=self.get_logger(),
            will=(p.MASTER_CONNECTION_TOPIC, master_conn('CONNECTIONBROKEN'), 1, True),
            birth=[(p.MASTER_CONNECTION_TOPIC, lambda: master_conn('ONLINE'), 1, True)])
        for name, rc in self.cfg.robots.items():
            for sub in (p.STATE, p.VISUALIZATION, p.CONNECTION):
                self.mqtt.subscribe(rc.topic(sub, self.cfg.interface_name),
                                    lambda _t, obj, _raw, n=name, s=sub: self.links[n].update(s, obj),
                                    qos=p.QOS[sub])

        self.talkers = {n: RobotTalker(rc, self.cfg, self.links[n], self.mqtt, self.get_logger())
                        for n, rc in self.cfg.robots.items()}
        self.tracer = Tracer(self)       # /vda5050/trace: only while someone (dashboard developer view) listens
        for t in self.talkers.values():
            t.tracer = t.tracer or self.tracer
            t.cause = [{'topic': '(bridge start-up)', 'type': '-', 'msg': {}}]

        # ---- ROS interfaces per robot
        self._servers = []
        self._self_nav = {}            # goal_pose -> a goal on our own navigate_to_pose server (cancellable like any goal)
        for name, rc in self.cfg.robots.items():
            t = self.talkers[name]
            self._servers.append(ActionServer(
                self, NavigateToPose, self.cfg.ros_name(name, 'navigate_to_pose'),
                execute_callback=lambda gh, t=t: self._guarded_nav(t, gh),
                goal_callback=lambda goal, t=t: self._goal_cb(t, goal),
                cancel_callback=lambda _gh: CancelResponse.ACCEPT,
                callback_group=self.group))
            self.create_subscription(PoseWithCovarianceStamped, self.cfg.ros_name(name, 'initialpose'),
                                     self._safe('initialpose', lambda msg, t=t: self._initialpose_cb(t, msg)), 10,
                                     callback_group=self.group)
            self._self_nav[name] = ActionClient(self, NavigateToPose, self.cfg.ros_name(name, 'navigate_to_pose'),
                                                callback_group=self.group)
            self.create_subscription(PoseStamped, self.cfg.ros_name(name, 'goal_pose'),
                                     self._safe('goal_pose', lambda msg, t=t: self._goal_pose_cb(t, msg)), 10,
                                     callback_group=self.group)
            if rc.jack is not None:
                for leaf, act in (('jack_up', 'pick'), ('jack_down', 'drop')):
                    self.create_service(Trigger, self.cfg.ros_name(name, leaf),
                                        lambda req, resp, t=t, a=act: self._jack_cb(t, a, resp),
                                        callback_group=self.group)
            names = [self.cfg.ros_name(name, x) for x in ('navigate_to_pose', 'initialpose', 'goal_pose')]
            if rc.jack is not None:
                names += [self.cfg.ros_name(name, x) for x in ('jack_up', 'jack_down')]
            self.get_logger().info(f'[{name}] serving {", ".join(names)} -> {rc.topic(p.ORDER).rsplit("/", 1)[0]}/...')

        self.create_subscription(Header, self.cfg.heartbeat_topic, self._safe('heartbeat', self._heartbeat_cb), 10,
                                 callback_group=self.group)
        self.get_logger().info(f'forwarding {self.cfg.heartbeat_topic} -> {p.HEARTBEAT_PREFIX}/<fleet>')

        self.mqtt.start()
        threading.Thread(target=self._initial_state_requests, daemon=True).start()

    # ------------------------------------------------------------------ helpers
    def _safe(self, what, fn):
        """Wrap a subscription callback: log exceptions instead of letting them kill the executor."""
        def cb(msg):
            try:
                fn(msg)
            except Exception as e:      # noqa: BLE001
                self.get_logger().error(f'{what} callback failed: {e!r}')
        return cb

    # ------------------------------------------------------------------ start-up
    def _initial_state_requests(self):
        """Ask every robot for a state report as soon as MQTT is up (robots otherwise report only on
        events / every 30 s) - so poses are known before the first goal arrives."""
        if self.mqtt.wait_connected(30.0):
            for t in self.talkers.values():
                t.state_request()

    # ------------------------------------------------------------------ navigate_to_pose
    def _goal_cb(self, t, goal):
        try:
            t.require_ready()
        except CommandError as e:
            self.get_logger().error(f'[{t.name}] navigate_to_pose goal REJECTED: {e}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _guarded_nav(self, t: RobotTalker, gh):
        """An exception must fail THIS goal only, never kill the bridge (all robots would stop)."""
        try:
            return self._execute_nav(t, gh)
        except Exception as e:      # noqa: BLE001
            self.get_logger().error(f'[{t.name}] goal failed with an internal error: {e!r}')
            try:
                gh.abort()
            except Exception:       # noqa: BLE001 - already terminal
                pass
            return NavigateToPose.Result()

    def _execute_nav(self, t: RobotTalker, gh):
        gen = t.next_gen()
        t.cause = [ros_entry(f'{self.cfg.ros_name(t.name, "navigate_to_pose")} (action goal)', gh.request)]
        pose = gh.request.pose.pose
        q = pose.orientation
        goal = (pose.position.x, pose.position.y, m.yaw_from_quaternion(q.x, q.y, q.z, q.w))
        if gh.request.pose.header.frame_id not in ('', 'map'):
            self.get_logger().warning(f'[{t.name}] goal frame "{gh.request.pose.header.frame_id}" treated as map')
        self.get_logger().info(f'[{t.name}] goal ({goal[0]:.2f}, {goal[1]:.2f}, {math.degrees(goal[2]):.0f} deg)')
        result = NavigateToPose.Result()
        try:
            order_id, goal_node, baseline = t.start_navigation(goal, gen)
        except CommandError as e:
            self.get_logger().error(f'[{t.name}] goal ABORTED before sending: {e}')
            gh.abort()
            return result

        fb = NavigateToPose.Feedback()

        def feedback(robot_pose):
            if robot_pose is None:
                return
            fb.current_pose.header.frame_id = 'map'
            fb.current_pose.header.stamp = self.get_clock().now().to_msg()
            fb.current_pose.pose.position.x, fb.current_pose.pose.position.y = robot_pose[0], robot_pose[1]
            qx, qy, qz, qw = m.quaternion_from_yaw(robot_pose[2])
            o = fb.current_pose.pose.orientation
            o.x, o.y, o.z, o.w = qx, qy, qz, qw
            fb.distance_remaining = float(math.hypot(goal[0] - robot_pose[0], goal[1] - robot_pose[1]))
            gh.publish_feedback(fb)

        outcome, detail = t.follow_navigation(order_id, goal_node, baseline, gen,
                                              lambda: gh.is_cancel_requested, feedback)
        # NB: rclpy forbids one logging call site to change severity between calls - so one call
        # per severity, never `(info if ok else warning)(...)`.
        text = f'[{t.name}] goal {outcome}: {detail} (order {order_id})'
        if outcome == 'SUCCEEDED':
            self.get_logger().info(text)
            gh.succeed()
        elif outcome == 'CANCELED':
            self.get_logger().info(text)
            gh.canceled()
        else:                                          # FAILED, PREEMPTED
            self.get_logger().warning(text)
            gh.abort()
        return result

    # ------------------------------------------------------------------ jack (pick / drop)
    def _jack_cb(self, t: RobotTalker, action_type: str, resp):
        self.get_logger().info(f'[{t.name}] {action_type} requested')
        leaf = 'jack_up' if action_type == 'pick' else 'jack_down'
        t.cause = [{'topic': f'{self.cfg.ros_name(t.name, leaf)} (service call)', 'type': 'std_srvs/srv/Trigger', 'msg': {}}]
        try:
            ok, detail = t.run_load_action(action_type)
        except Exception as e:      # noqa: BLE001 - answer the caller, never kill the bridge
            ok, detail = False, f'internal error: {e!r}'
        resp.success, resp.message = bool(ok), str(detail)
        if ok:
            self.get_logger().info(f'[{t.name}] {action_type} OK: {detail}')
        else:
            self.get_logger().error(f'[{t.name}] {action_type} FAILED: {detail}')
        return resp

    # ------------------------------------------------------------------ dashboard topics
    def _initialpose_cb(self, t: RobotTalker, msg):
        t.cause = [ros_entry(self.cfg.ros_name(t.name, 'initialpose'), msg)]
        pp = msg.pose.pose
        yaw = m.yaw_from_quaternion(pp.orientation.x, pp.orientation.y, pp.orientation.z, pp.orientation.w)
        if not t.init_position(pp.position.x, pp.position.y, yaw):
            self.get_logger().error(f'[{t.name}] initialpose dropped (MQTT not connected)')

    def _goal_pose_cb(self, t: RobotTalker, msg):
        """Dashboard / RViz "go here". Sent as a goal to our own navigate_to_pose server (not run on the side), so it
        shows in the action status like an RMF goal and a cancel - the dashboard E-STOP cancels ALL goals of the
        action - stops it. Before 2026-10-14 such a goal could not be cancelled at all in VDA 5050 mode."""
        client = self._self_nav[t.name]
        if not client.server_is_ready():
            self.get_logger().error(f'[{t.name}] goal_pose not sent: own navigate_to_pose server not ready')
            return
        goal = NavigateToPose.Goal()
        goal.pose = msg
        if not goal.pose.header.frame_id:
            goal.pose.header.frame_id = 'map'
        q = msg.pose.orientation
        self.get_logger().info(f'[{t.name}] goal_pose ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}, '
                               f'{math.degrees(m.yaw_from_quaternion(q.x, q.y, q.z, q.w)):.0f} deg) -> navigate_to_pose')
        client.send_goal_async(goal)

    # ------------------------------------------------------------------ heartbeat
    def _heartbeat_cb(self, msg: Header):
        fleet = msg.frame_id
        try:
            topic = p.heartbeat_topic(fleet)
        except ValueError:
            return
        if fleet not in self._known_fleets and fleet not in self._hb_unknown:
            self._hb_unknown.add(fleet)
            self.get_logger().warning(f'heartbeat from fleet "{fleet}" (not in config) - forwarded anyway')
        seq = self._hb_seq.get(fleet, 0)
        self._hb_seq[fleet] = seq + 1
        hb = m.heartbeat(fleet, seq, p.iso_timestamp())
        self.mqtt.publish_json(topic, hb, qos=0)
        if self.tracer.due(f'heartbeat/{fleet}', 'heartbeat'):
            self.tracer.emit('out', None, f'heartbeat/{fleet}', topic, hb, [ros_entry(self.cfg.heartbeat_topic, msg)])

    # ------------------------------------------------------------------ shutdown
    def shutdown(self):
        self.mqtt.stop(goodbye=[(p.MASTER_CONNECTION_TOPIC, self._master_conn('OFFLINE'), 1, True)])


def main(args=None):
    rclpy.init(args=args)
    node = TalkerNode()
    executor = MultiThreadedExecutor(num_threads=max(8, 3 * len(node.cfg.robots) + 2))
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
