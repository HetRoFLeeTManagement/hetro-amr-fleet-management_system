#!/usr/bin/env python3
"""vda5050_listener - laptop side, direction robots -> laptop.

Receives every robot's VDA 5050 messages from MQTT, accepts only messages that follow the standard
(vda5050/decode.py), and re-publishes on the laptop's LOCAL ROS graph (CycloneDDS on 127.0.0.1, domain 0)
exactly what the RMF fleet adapters (RobotClientAPI.py) and the dashboard (fleet_bridge.py) read today:

  MQTT (from robot <mfr>/<sn>)                         ROS on the laptop (robot <r>)
  ---------------------------------------------------  -----------------------------------------------------------
  visualization / state  agvPosition                   /tf  map -> <base_frame>          (RMF pose, dashboard map)
  state / visualization  localizationScore             <prefix>/<r>/amcl_pose  RELIABLE+TRANSIENT_LOCAL, cov[0]
  state  batteryState                                  <prefix>/limo1/status, /limo2_status (limo_msgs/LimoStatus)
                                                       <prefix>/hiwonderN/battery_status (UInt16 mV)
                                                       <prefix>/turtlebot1/battery_state (sensor_msgs/BatteryState)
  visualization  velocity                              <prefix>/<r>/odom  (twist only - dashboard speed/online)
  state  loads / information jackState                 <prefix>/limo2/jack_state  String, latched (payload_capability)
  connection + everything                              /vda5050/robot_states  String JSON, 1 Hz (dashboard/debug)

The talker (talker_node.py) independently uses state/visualization/connection for command results.
"""

import json
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String, UInt16
from tf2_msgs.msg import TFMessage

from . import config as config_mod
from .mqtt_link import MqttLink
from .vda5050 import decode
from .vda5050 import protocol as p
from .vda5050.messages import quaternion_from_yaw
from .trace import Tracer, ros_entry

try:                                   # from ~/ros2_fleet/install (dds/env_localhost.sh sources it)
    from limo_msgs.msg import LimoStatus
except ImportError:                    # pragma: no cover - reported at start-up
    LimoStatus = None

NODE_NAME = 'vda5050_listener'
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class RobotMirror:
    """Per-robot publishers + what was last received."""

    def __init__(self, node, rc, cfg):
        self.rc, self.cfg, self.node = rc, cfg, node
        self.headers = decode.HeaderTracker()
        self.connection = None
        self.connection_t = None        # monotonic time the last connection message arrived
        self.last_rx = None             # monotonic time of the last accepted state/visualization
        self.online_logged = None
        self.last_amcl_t = 0.0
        self.last_cov0 = None
        self.jack = None
        self.last_jack_pub = 0.0
        self.summary = {}
        self._tr = None                 # conversion trace of the MQTT message being handled (None = not sampled)
        self.skew_s = None
        self.counts = {'accepted': 0, 'rejected': 0, 'duplicates': 0}
        self.last_reject = {}           # reason -> monotonic time (log throttling)

        n = rc.name
        self.amcl_pub = node.create_publisher(PoseWithCovarianceStamped, cfg.ros_name(n, 'amcl_pose'), LATCHED)
        self.odom_pub = node.create_publisher(Odometry, cfg.ros_name(n, 'odom'), 10) if cfg.publish_odom else None
        self.jack_pub = node.create_publisher(String, cfg.ros_name(n, 'jack_state'), LATCHED) if rc.jack else None
        self.batt_pub = None
        if rc.battery is not None:
            kind = {'limo_status': LimoStatus, 'uint16_mv': UInt16, 'battery_state': BatteryState}[rc.battery.type]
            if kind is None:
                node.get_logger().error(f'[{n}] limo_msgs not found - source ~/ros2_fleet/install/setup.bash; '
                                        f'{rc.battery.topic} will NOT be published')
            else:
                self.batt_pub = node.create_publisher(kind, cfg.ros_topic(rc.battery.topic), 10)
        outs = [f'/tf map->{rc.base_frame}', cfg.ros_name(n, 'amcl_pose')]
        if self.batt_pub:
            outs.append(cfg.ros_topic(rc.battery.topic))
        if self.odom_pub:
            outs.append(cfg.ros_name(n, 'odom'))
        if self.jack_pub:
            outs.append(cfg.ros_name(n, 'jack_state'))
        node.get_logger().info(f'[{n}] {rc.topic(p.STATE).rsplit("/", 1)[0]}/... -> {", ".join(outs)}')

    # ------------------------------------------------------------------ helpers
    def stamp(self, msg):
        if self.cfg.stamp == 'robot' and msg.get('timestamp'):
            try:
                t = p.parse_timestamp(msg['timestamp']).timestamp()
                return Time(nanoseconds=int(t * 1e9)).to_msg()
            except ValueError:
                pass
        return self.node.get_clock().now().to_msg()

    def note_skew(self, msg):
        try:
            self.skew_s = round(time.time() - p.parse_timestamp(msg['timestamp']).timestamp(), 3)
        except (KeyError, ValueError, TypeError):
            pass

    # ------------------------------------------------------------------ publishing
    def _out(self, pub, msg):
        pub.publish(msg)
        if self._tr is not None:
            self._tr.append(ros_entry(pub.topic_name, msg))

    def publish_pose(self, msg, force_amcl=False):
        ps = decode.pose(msg)
        if ps is None:
            return
        x, y, theta, map_id, initialized, score = ps
        if map_id != self.cfg.map_id:
            self.node.warn_once(f'{self.rc.name}-map', f'[{self.rc.name}] mapId "{map_id}" != "{self.cfg.map_id}" - pose ignored')
            return
        stamp = self.stamp(msg)
        qx, qy, qz, qw = quaternion_from_yaw(theta)
        if initialized:                                 # never publish a TF for a robot that is not localized
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'map', self.rc.base_frame
            t.transform.translation.x, t.transform.translation.y = x, y
            r = t.transform.rotation
            r.x, r.y, r.z, r.w = qx, qy, qz, qw
            self._out(self.node.tf_pub, TFMessage(transforms=[t]))
        cov0 = decode.covariance0(initialized, score, self.cfg.missing_score_cov)
        now = time.monotonic()
        changed = self.last_cov0 is None or abs(cov0 - self.last_cov0) > 0.05
        if force_amcl or changed or now - self.last_amcl_t >= 1.0 / max(self.cfg.amcl_pose_rate_hz, 0.1):
            a = PoseWithCovarianceStamped()
            a.header.stamp, a.header.frame_id = stamp, 'map'
            a.pose.pose.position.x, a.pose.pose.position.y = x, y
            o = a.pose.pose.orientation
            o.x, o.y, o.z, o.w = qx, qy, qz, qw
            cov = [0.0] * 36
            info = decode.info_entry(msg, 'amclCovariance')        # display only (dashboard sigma)
            cov[0] = cov0                                            # RMF COV_GATE: standard field only
            cov[7] = float(decode.info_reference(info, 'cov_yy', cov0))
            cov[35] = float(decode.info_reference(info, 'cov_yawyaw', cov0))
            a.pose.covariance = cov
            self._out(self.amcl_pub, a)
            self.last_amcl_t, self.last_cov0 = now, cov0

    def publish_odom(self, msg):
        v = decode.velocity(msg)
        if self.odom_pub is None or v is None:
            return
        o = Odometry()
        o.header.stamp = self.stamp(msg)
        o.header.frame_id, o.child_frame_id = f'{self.rc.name}_odom', self.rc.base_frame
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = v
        self._out(self.odom_pub, o)

    def publish_battery(self, msg):
        if self.batt_pub is None:
            return
        volts = decode.battery_volts(msg, self.rc.battery)
        if volts is None:
            return
        kind = self.rc.battery.type
        if kind == 'limo_status':
            b = LimoStatus()
            b.header.stamp = self.stamp(msg)
            b.battery_voltage = volts
        elif kind == 'uint16_mv':
            b = UInt16(data=max(0, min(65535, int(round(volts * 1000.0)))))
        else:
            b = BatteryState()
            b.header.stamp = self.stamp(msg)
            b.voltage = volts
            pct = decode.battery_percent(msg)
            b.percentage = float('nan') if pct is None else pct / 100.0
            charging = bool((msg.get('batteryState') or {}).get('charging'))
            b.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging
                                     else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
            b.present = True
        self._out(self.batt_pub, b)

    def publish_jack(self, value, force=False):
        if self.jack_pub is None or value is None:
            return
        now = time.monotonic()
        if force or value != self.jack or now - self.last_jack_pub >= 1.0:   # like jack_server: 1 Hz + on change
            self._out(self.jack_pub, String(data=value))
            self.jack, self.last_jack_pub = value, now

    # ------------------------------------------------------------------ incoming MQTT (paho thread)
    def on_mqtt(self, subtopic, msg):
        try:
            decode.check(subtopic, msg, self.rc.manufacturer, self.rc.serial_number, self.cfg.strict_schema)
        except decode.Rejected as e:
            self.counts['rejected'] += 1
            key = str(e)[:80]
            if time.monotonic() - self.last_reject.get(key, 0.0) > 10.0:
                self.last_reject[key] = time.monotonic()
                self.node.get_logger().warning(f'[{self.rc.name}] {subtopic} REJECTED: {e}')
            return
        if not self.headers.accept(subtopic, msg.get('headerId')):
            self.counts['duplicates'] += 1
            return
        self.counts['accepted'] += 1
        self.note_skew(msg)
        tracer = self.node.tracer
        self._tr = [] if tracer.due(f'{self.rc.name}/{subtopic}', subtopic) else None
        try:
            self._handle(subtopic, msg)
        finally:
            if self._tr is not None:
                tracer.emit('in', self.rc.name, subtopic, self.rc.topic(subtopic, self.cfg.interface_name), msg, self._tr)
                self._tr = None

    def _handle(self, subtopic, msg):
        if subtopic == p.CONNECTION:
            self.connection, self.connection_t = msg.get('connectionState'), time.monotonic()
            if self.connection == 'ONLINE':
                self.headers.reset()                     # (re)started AGV: its headerIds begin again
            self.node.get_logger().info(f'[{self.rc.name}] connection {self.connection}')
            if self.connection != 'ONLINE':
                self.publish_jack('OFFLINE', force=True)
            return
        if subtopic == p.FACTSHEET:
            self.node.get_logger().info(f'[{self.rc.name}] factsheet received')
            return
        self.last_rx = time.monotonic()
        if subtopic == p.VISUALIZATION:
            self.publish_pose(msg)
            self.publish_odom(msg)
        elif subtopic == p.STATE:
            self.publish_pose(msg, force_amcl=self.last_cov0 is None)
            self.publish_battery(msg)
            self.publish_jack(decode.jack_state(msg))
            self.summary = decode.summary(msg)

    # ------------------------------------------------------------------ 1 Hz housekeeping
    def tick(self):
        age = None if self.last_rx is None else time.monotonic() - self.last_rx
        dead_notice = (self.connection in ('OFFLINE', 'CONNECTIONBROKEN')
                       and (self.last_rx is None or self.connection_t is None or self.last_rx <= self.connection_t))
        online = not dead_notice and age is not None and age <= self.cfg.link_stale_s
        if online != self.online_logged:
            if online:
                self.node.get_logger().info(f'[{self.rc.name}] ONLINE')
            elif self.online_logged is not None:
                why = self.connection if dead_notice else ('never heard' if age is None else f'silent {age:.1f} s')
                self.node.get_logger().warning(f'[{self.rc.name}] OFFLINE ({why}) - its mirrored topics stop')
            self.online_logged = online
        if not online and self.jack_pub is not None and self.jack not in (None, 'OFFLINE'):
            self.publish_jack('OFFLINE', force=True)
        elif online and self.jack is not None:
            self.publish_jack(self.jack)             # keep the 1 Hz refresh RobotClientAPI expects (max age 5 s)
        return {'online': online, 'connection': self.connection,
                'last_heard_s': None if age is None else round(age, 2), 'clock_skew_s': self.skew_s,
                'messages': dict(self.counts), 'lost_messages': self.headers.gaps, **self.summary}


class ListenerNode(Node):
    def __init__(self):
        super().__init__(NODE_NAME)
        cfg_path = self.declare_parameter('config', '').value or config_mod.default_config_path()
        self.cfg = config_mod.load(cfg_path)
        prefix = self.declare_parameter('ros_prefix', '__from_config__').value
        if prefix != '__from_config__':
            self.cfg.ros_prefix = prefix
        self.get_logger().info(
            f'config {cfg_path}: {len(self.cfg.robots)} robots, ROS prefix "{self.cfg.ros_prefix}", '
            f'MQTT {self.cfg.mqtt_host}:{self.cfg.mqtt_port}, strict schema {self.cfg.strict_schema}, '
            f'stamp {self.cfg.stamp}')
        self._warned = set()
        self.tf_pub = self.create_publisher(TFMessage, self.cfg.ros_topic('/tf'), 100)
        self.states_pub = self.create_publisher(String, self.cfg.ros_topic(self.cfg.robot_states_topic), 10)
        self.tracer = Tracer(self)       # /vda5050/trace: only while someone (dashboard developer view) listens
        self.mirrors = {n: RobotMirror(self, rc, self.cfg) for n, rc in self.cfg.robots.items()}

        client_id = self.cfg.mqtt_client_id.replace('talker', 'listener')
        if client_id == self.cfg.mqtt_client_id:
            client_id += '_listener'
        self.mqtt = MqttLink(self.cfg.mqtt_host, self.cfg.mqtt_port, client_id, self.cfg.mqtt_keepalive_s,
                             self.cfg.mqtt_username, self.cfg.mqtt_password, logger=self.get_logger())
        for name, rc in self.cfg.robots.items():
            for sub in (p.STATE, p.VISUALIZATION, p.CONNECTION, p.FACTSHEET):
                self.mqtt.subscribe(rc.topic(sub, self.cfg.interface_name),
                                    lambda _t, obj, _raw, m=self.mirrors[name], s=sub: m.on_mqtt(s, obj),
                                    qos=p.QOS[sub])
        self.create_timer(1.0, self._tick)
        self.mqtt.start()

    def warn_once(self, key, text):
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warning(text)

    def _tick(self):
        states = {n: m.tick() for n, m in self.mirrors.items()}
        self.states_pub.publish(String(data=json.dumps({'t': p.iso_timestamp(), 'robots': states},
                                                       separators=(',', ':'))))

    def shutdown(self):
        self.mqtt.stop()


def main(args=None):
    rclpy.init(args=args)
    node = ListenerNode()
    executor = MultiThreadedExecutor(num_threads=2)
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
