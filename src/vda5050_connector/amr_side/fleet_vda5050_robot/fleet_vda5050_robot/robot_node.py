#!/usr/bin/env python3
"""vda5050_robot - the robot side of the VDA 5050 link (one instance per robot, runs ON the robot).

Reads the robot's EXISTING ROS topics and calls its existing Nav2 action / jack services - it changes nothing in
the robot's stack. Talks to the laptop only through MQTT (broker on the laptop, 192.168.0.140:1883):

  robot ROS (local)                                    MQTT (VDA 5050 v2.0.0)
  TF map -> <base_frame>, /<r>/amcl_pose, /<r>/odom  -> uagv/v2/<mfr>/<sn>/visualization (5 Hz), state (1 Hz + events)
  battery topic, /limo2/jack_state                    -> state.batteryState, state.loads / information
  Nav2 /<r>/navigate_to_pose results, jack responses  -> state.lastNodeId / nodeStates / actionStates / errors
  /<r>/navigate_to_pose goal / cancel                 <- order / instantActions cancelOrder
  /limo2/jack_up, /limo2/jack_down                    <- order node action pick / drop
  /<r>/initialpose                                    <- instantActions initPosition
  /rmf_fleet_heartbeat (republished locally)          <- fms/v1/heartbeat/<fleet>
  connection ONLINE (retained) / Last Will CONNECTIONBROKEN / OFFLINE on clean stop

  ros2 run fleet_vda5050_robot robot --ros-args -p config:=<path>/config/<robot>.yaml
"""

import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from std_msgs.msg import Header, String, UInt16
from std_srvs.srv import Trigger
from sensor_msgs.msg import BatteryState
import tf2_ros

from . import config as config_mod
from .agv import Agv
from .mqtt_link import MqttLink
from .vda5050 import protocol as p

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_CANCELED: 'CANCELED',
          GoalStatus.STATUS_ABORTED: 'FAILED'}


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RobotNode(Node):
    """ROS side + the `io` interface used by Agv."""

    def __init__(self):
        super().__init__('vda5050_robot')
        path = self.declare_parameter('config', '').value
        if not path:
            raise SystemExit('parameter "config" (path to config/<robot>.yaml) is required')
        self.cfg = config_mod.load(path)
        host = self.declare_parameter('mqtt_host', '').value          # override (tests: localhost)
        if host:
            self.cfg.mqtt_host = host
        c = self.cfg
        self.group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._amcl = None              # (cov_xx, cov_yy, cov_yawyaw, t)
        self._odom = None              # (vx, vy, w, t)
        self._batt = None              # (volts, charging, t)
        self._jack = None              # (state, t)
        self._goal = None              # current Nav2 goal: {'cb', 'handle', 'cancel', 'ended', 'on_end'}

        # ---- local ROS interfaces (existing robot names, read / call only)
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self, spin_thread=False)
        self.create_subscription(PoseWithCovarianceStamped, c.amcl_topic, self._on_amcl, LATCHED,
                                 callback_group=self.group)
        self.create_subscription(Odometry, c.odom_topic, self._on_odom, qos_profile_sensor_data,
                                 callback_group=self.group)
        if c.battery is not None:
            kind, conv = self._battery_kind(c.battery.type)
            if kind is not None:
                self.create_subscription(kind, c.battery.topic, lambda m: self._on_batt(conv(m)),
                                         qos_profile_sensor_data, callback_group=self.group)
        self.nav = ActionClient(self, NavigateToPose, c.nav_action, callback_group=self.group)
        self.initpose_pub = self.create_publisher(PoseWithCovarianceStamped, c.initialpose_topic, 10)
        self.hb_pub = self.create_publisher(Header, c.heartbeat_topic, 10) if c.relay_heartbeat else None
        if c.jack is not None:
            self.create_subscription(String, c.jack.state_topic, self._on_jack, LATCHED, callback_group=self.group)
            self.jack_cli = {'pick': self.create_client(Trigger, c.jack.up_service, callback_group=self.group),
                             'drop': self.create_client(Trigger, c.jack.down_service, callback_group=self.group)}

        # ---- VDA 5050 logic + MQTT
        self.agv = Agv(c, self, self._publish, self.get_logger())
        conn_topic = c.topic(p.CONNECTION)
        self.mqtt = MqttLink(c.mqtt_host, c.mqtt_port, c.client_id, c.mqtt_keepalive_s, c.mqtt_username,
                             c.mqtt_password, logger=self.get_logger(),
                             will=(conn_topic, self.agv.connection('CONNECTIONBROKEN'), 1, True),
                             birth=[(conn_topic, lambda: self.agv.connection('ONLINE'), 1, True)])
        self.mqtt.subscribe(c.topic(p.ORDER), lambda _t, o, _r: self.agv.on_order(o), qos=0)
        self.mqtt.subscribe(c.topic(p.INSTANT_ACTIONS), lambda _t, o, _r: self.agv.on_instant_actions(o), qos=0)
        if self.hb_pub is not None:
            self.mqtt.subscribe(c.heartbeat_mqtt_topic(), self._on_heartbeat, qos=0)
        self._vis_n = 0
        self._vis_idle_every = max(1, round(c.visualization_hz / max(0.1, c.visualization_idle_hz)))
        self.create_timer(1.0 / c.visualization_hz, self._vis_tick, callback_group=self.group)
        self.create_timer(c.state_period_s, self._state_tick, callback_group=self.group)
        self.get_logger().info(
            f'{c.name}: {c.topic(p.STATE).rsplit("/", 1)[0]}/* <-> broker {c.mqtt_host}:{c.mqtt_port}; TF map->{c.base_frame}, '
            f'{c.amcl_topic}, {c.odom_topic}, {c.battery.topic if c.battery else "no battery"}, nav {c.nav_action}'
            + (f', jack {c.jack.up_service}/{c.jack.down_service}' if c.jack else ''))
        self.mqtt.start()

    # ================================================================== ROS inputs
    def _battery_kind(self, t):
        if t == 'limo_status':
            try:
                from limo_msgs.msg import LimoStatus
            except ImportError:
                self.get_logger().error('limo_msgs not found - source the robot workspace; battery not reported')
                return None, None
            return LimoStatus, lambda m: (float(m.battery_voltage), False)
        if t == 'uint16_mv':
            return UInt16, lambda m: (m.data / 1000.0, False)
        return BatteryState, lambda m: (float(m.voltage),
                                        m.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING)

    def _on_amcl(self, m):
        c = m.pose.covariance
        with self._lock:
            self._amcl = (float(c[0]), float(c[7]), float(c[35]), time.monotonic())

    def _on_odom(self, m):
        t = m.twist.twist
        with self._lock:
            self._odom = (t.linear.x, t.linear.y, t.angular.z, time.monotonic())

    def _on_batt(self, vc):
        with self._lock:
            self._batt = (vc[0], vc[1], time.monotonic())

    def _on_jack(self, m):
        with self._lock:
            self._jack = (m.data, time.monotonic())

    def _on_heartbeat(self, _topic, obj, _raw):
        if isinstance(obj, dict) and obj.get('fleet') == self.cfg.fleet:
            h = Header()
            h.stamp = self.get_clock().now().to_msg()
            h.frame_id = self.cfg.fleet
            self.hb_pub.publish(h)

    def _fresh(self, t, max_age):
        return t is not None and time.monotonic() - t <= max_age

    # ================================================================== io for Agv
    def pose(self):
        try:
            tr = self.tf.lookup_transform(self.cfg.map_frame, self.cfg.base_frame, Time())
        except Exception:      # noqa: BLE001 - no TF yet
            return None
        age = (self.get_clock().now() - Time.from_msg(tr.header.stamp)).nanoseconds / 1e9
        t = tr.transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation), age <= self.cfg.pose_max_age_s

    def localization_score(self):
        with self._lock:
            a = self._amcl
        return None if a is None else max(0.0, min(1.0, 1.0 - a[0]))

    def amcl_cov(self):
        with self._lock:
            a = self._amcl
        return None if a is None else a[:3]

    def velocity(self):
        with self._lock:
            o = self._odom
        return o[:3] if o is not None and self._fresh(o[3], self.cfg.data_max_age_s) else None

    def battery(self):
        with self._lock:
            b = self._batt
        return (b[0], b[1]) if b is not None and self._fresh(b[2], self.cfg.data_max_age_s) else None

    def jack_state(self):
        with self._lock:
            j = self._jack
        if j is None:
            return None
        return j[0] if self._fresh(j[1], self.cfg.data_max_age_s) else 'UNKNOWN'

    def init_pose(self, x, y, theta):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = self.cfg.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        o = m.pose.pose.orientation
        o.x, o.y, o.z, o.w = quat(theta)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25                      # sigma 0.5 m, like RViz / the dashboard
        cov[35] = 0.06853891945
        m.pose.covariance = cov
        self.initpose_pub.publish(m)

    def navigate(self, x, y, theta, done_cb):
        g = {'cb': done_cb, 'handle': None, 'cancel': False, 'ended': False, 'on_end': []}
        with self._lock:
            self._goal = g
        if not self.nav.wait_for_server(timeout_sec=2.0):
            self._goal_ended(g, 'FAILED', f'{self.cfg.nav_action} not available (Nav2 not running?)')
            return
        m = NavigateToPose.Goal()
        m.pose.header.frame_id = self.cfg.map_frame
        m.pose.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        o = m.pose.pose.orientation
        o.x, o.y, o.z, o.w = quat(theta)
        self.nav.send_goal_async(m).add_done_callback(lambda f, g=g: self._goal_response(f, g))

    def _goal_response(self, fut, g):
        try:
            gh = fut.result()
        except Exception as e:      # noqa: BLE001
            self._goal_ended(g, 'FAILED', f'goal send failed: {e!r}')
            return
        if not gh.accepted:
            self._goal_ended(g, 'FAILED', 'Nav2 rejected the goal')
            return
        with self._lock:
            g['handle'] = gh
            cancel_now = g['cancel']                 # cancelled while it was being sent
        if cancel_now:
            gh.cancel_goal_async()
        gh.get_result_async().add_done_callback(
            lambda f, g=g: self._goal_ended(g, STATUS.get(f.result().status, 'FAILED'),
                                            f'Nav2 status {f.result().status}'))

    def _goal_ended(self, g, status, text):
        """The Nav2 goal is over (result, rejection or send failure): tell Agv and whoever waits for its end."""
        with self._lock:
            g['ended'] = True
            waiting, g['on_end'] = g['on_end'], []
        g['cb'](status, text)                        # Agv ignores results of cancelled goals (nav_token)
        for fn in waiting:
            fn()

    def cancel_navigation(self, on_stopped=None):
        """Cancel the current Nav2 goal; on_stopped() runs once Nav2 has really ended it (at once if no goal)."""
        with self._lock:
            g = self._goal
            if g is None or g['ended']:
                gh = None
            else:
                g['cancel'] = True
                gh = g['handle']
                if on_stopped is not None:
                    g['on_end'].append(on_stopped)
                    on_stopped = None
        if gh is not None:
            gh.cancel_goal_async()
        if on_stopped is not None:
            on_stopped()

    def jack(self, action_type, done_cb):
        cli = self.jack_cli.get(action_type)
        if cli is None or not cli.wait_for_service(timeout_sec=2.0):
            done_cb(False, f'{action_type}: jack service not available (jack_server running?)')
            return

        def finished(f):
            try:
                r = f.result()
                done_cb(bool(r.success), r.message)
            except Exception as e:      # noqa: BLE001
                done_cb(False, f'jack call failed: {e!r}')
        cli.call_async(Trigger.Request()).add_done_callback(finished)

    # ================================================================== output
    def _publish(self, subtopic, msg):
        self.mqtt.publish_json(self.cfg.topic(subtopic), msg, qos=p.QOS[subtopic])

    def _vis_tick(self):
        # full rate while busy / moving, every n-th tick when idle (5 Hz -> 2.5 Hz: the pose RMF reads is then
        # <= 0.4 s old, inside its 1 s freshness limit) - idle robots are most of the fleet most of the time
        self._vis_n += 1
        if self.mqtt.connected and (self._vis_n % self._vis_idle_every == 0 or self.agv.busy()):
            self.agv.publish_visualization()

    def _state_tick(self):
        self.agv.tick()
        if self.mqtt.connected:
            self.agv.publish_state()

    def shutdown(self):
        if self.agv.navigating:          # never leave Nav2 driving an order nobody follows any more
            self.cancel_navigation()
        self.mqtt.stop(goodbye=[(self.cfg.topic(p.CONNECTION), self.agv.connection('OFFLINE'), 1, True)])


def main(args=None):
    rclpy.init(args=args)
    node = RobotNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
