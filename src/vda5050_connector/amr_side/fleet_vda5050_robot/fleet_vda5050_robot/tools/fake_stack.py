#!/usr/bin/env python3
"""Fake robot ROS stacks for laptop tests of the robot side (NOT for robots). Per robot, with the real names:
  TF map -> <base_frame> (20 Hz), /<r>/amcl_pose (latched, 1 Hz), /<r>/odom (20 Hz), battery topic (1 Hz, robot's type),
  action /<r>/navigate_to_pose (drives straight at --speed; goals with x >= 50 abort = unreachable; preempt/cancel),
  /<r>/initialpose (teleport), limo2: /limo2/jack_up|jack_down + /limo2/jack_state with jack_server's rules
  (UP only from 0, DOWN only from 1, MOVING_* while moving).
Run it on a different ROS_DOMAIN_ID than the laptop bridge (its names are the same as the bridge's mirror).

  ROS_DOMAIN_ID=1 ros2 run fleet_vda5050_robot fake_stack --robots limo1,limo2 [--speed 1.0]
"""

import argparse
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String, UInt16
from std_srvs.srv import Trigger
import tf2_ros

CANCEL_S = 0.3                         # time the fake Nav2 needs to end a cancelled goal

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ROBOTS = {   # name: (base_frame, dock x, y, yaw, battery type, battery topic, volts)
    'limo1': ('limo1_base_link', 0.0, 2.90, math.pi, 'limo', '/limo1/status', 12.06),
    'limo2': ('limo2_base_footprint', 0.0, 3.75, math.pi, 'limo', '/limo2_status', 12.06),
    'hiwonder1': ('hiwonder1_base_footprint', 0.0, 4.60, math.pi, 'mv', '/hiwonder1/battery_status', 8.1),
    'hiwonder2': ('hiwonder2_base_footprint', 0.0, 5.40, -math.pi / 2, 'mv', '/hiwonder2/battery_status', 7.8),
    'turtlebot1': ('turtlebot1_base_footprint', 0.0, 6.25, math.pi, 'state', '/turtlebot1/battery_state', 12.28),
}


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class FakeRobot:
    def __init__(self, node, name, speed):
        self.n, self.name, self.speed = node, name, speed
        self.base, x, y, yaw, self.btype, btopic, self.volts = ROBOTS[name]
        self.pose = [x, y, yaw]
        self.v = [0.0, 0.0]
        self.lock = threading.Lock()
        self.goal_seq = 0
        self.cancelling = False        # like bt_navigator: a goal arriving while a cancel is handled is ABORTED
        g = ReentrantCallbackGroup()
        self.amcl_pub = node.create_publisher(PoseWithCovarianceStamped, f'/{name}/amcl_pose', LATCHED)
        self.odom_pub = node.create_publisher(Odometry, f'/{name}/odom', 10)
        if self.btype == 'limo':
            from limo_msgs.msg import LimoStatus
            self.batt_pub = node.create_publisher(LimoStatus, btopic, 10)
            self.LimoStatus = LimoStatus
        else:
            self.batt_pub = node.create_publisher(UInt16 if self.btype == 'mv' else BatteryState, btopic, 10)
        node.create_subscription(PoseWithCovarianceStamped, f'/{name}/initialpose', self._initialpose, 10)
        self.server = ActionServer(node, NavigateToPose, f'/{name}/navigate_to_pose', execute_callback=self._execute,
                                   goal_callback=lambda _g: GoalResponse.ACCEPT,
                                   cancel_callback=self._cancel_cb, callback_group=g)
        self.jack = None
        if name == 'limo2':
            self.jack = '0'
            self.jack_pub = node.create_publisher(String, '/limo2/jack_state', LATCHED)
            node.create_service(Trigger, '/limo2/jack_up', lambda q, r: self._jack('UP', r), callback_group=g)
            node.create_service(Trigger, '/limo2/jack_down', lambda q, r: self._jack('DOWN', r), callback_group=g)

    def _initialpose(self, m):
        p = m.pose.pose
        with self.lock:
            self.goal_seq += 1                       # a pose reset stops any drive (like AMCL jump + Nav2 abort)
            self.pose = [p.position.x, p.position.y,
                         math.atan2(2 * (p.orientation.w * p.orientation.z), 1 - 2 * p.orientation.z ** 2)]

    def _cancel_cb(self, _gh):
        with self.lock:
            self.cancelling = True
        return CancelResponse.ACCEPT

    def _execute(self, gh):
        with self.lock:
            if self.cancelling:                    # Nav2 SimpleActionServer::terminate_all() aborts pending goals
                gh.abort()
                return NavigateToPose.Result()
            self.goal_seq += 1
            seq = self.goal_seq
        tx, ty = gh.request.pose.pose.position.x, gh.request.pose.pose.position.y
        q = gh.request.pose.pose.orientation
        tyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t0 = time.monotonic()
        fb = NavigateToPose.Feedback()
        while rclpy.ok():
            time.sleep(0.05)
            with self.lock:
                if seq != self.goal_seq:                   # preempted by a newer goal / pose reset
                    self.v = [0.0, 0.0]
                    gh.abort()
                    return NavigateToPose.Result()
                cancel = gh.is_cancel_requested
            if cancel:                                      # stopping takes a moment on a real robot
                time.sleep(CANCEL_S)
                with self.lock:
                    self.v = [0.0, 0.0]
                    self.cancelling = False
                gh.canceled()
                return NavigateToPose.Result()
            with self.lock:
                if tx >= 50.0 and time.monotonic() - t0 > 0.5:
                    self.v = [0.0, 0.0]
                    gh.abort()                              # unreachable
                    return NavigateToPose.Result()
                dx, dy = tx - self.pose[0], ty - self.pose[1]
                d = math.hypot(dx, dy)
                step = self.speed * 0.05
                if d <= step:
                    self.pose = [tx, ty, tyaw]
                    self.v = [0.0, 0.0]
                    gh.succeed()
                    return NavigateToPose.Result()
                if tx < 50.0:
                    self.pose[0] += dx / d * step
                    self.pose[1] += dy / d * step
                    self.pose[2] = math.atan2(dy, dx)
                    self.v = [self.speed, 0.0]
                fb.distance_remaining = float(d)
            gh.publish_feedback(fb)
        return NavigateToPose.Result()

    def _jack(self, cmd, resp):
        with self.lock:
            need, moving, end = ('0', 'MOVING_UP', '1') if cmd == 'UP' else ('1', 'MOVING_DOWN', '0')
            if self.jack != need:
                resp.success, resp.message = False, f'refused: {cmd} only from {need}, jack is {self.jack}'
                return resp
            self.jack = moving
        self.jack_pub.publish(String(data=moving))
        time.sleep(0.8)
        with self.lock:
            self.jack = end
        self.jack_pub.publish(String(data=end))
        resp.success, resp.message = True, f'{cmd} done 0.80 s (fake)'
        return resp

    def tick_fast(self, tfb):
        with self.lock:
            x, y, yaw = self.pose
            v = list(self.v)
        now = self.n.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, 'map', self.base
        t.transform.translation.x, t.transform.translation.y = x, y
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = quat(yaw)
        tfb.sendTransform(t)
        o = Odometry()
        o.header.stamp = now
        o.twist.twist.linear.x, o.twist.twist.angular.z = v[0], v[1]
        self.odom_pub.publish(o)

    def tick_slow(self):
        with self.lock:
            x, y, yaw = self.pose
        a = PoseWithCovarianceStamped()
        a.header.frame_id = 'map'
        a.header.stamp = self.n.get_clock().now().to_msg()
        a.pose.pose.position.x, a.pose.pose.position.y = x, y
        o = a.pose.pose.orientation
        o.x, o.y, o.z, o.w = quat(yaw)
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = 0.03, 0.03, 0.01
        a.pose.covariance = cov
        self.amcl_pub.publish(a)
        if self.btype == 'limo':
            m = self.LimoStatus()
            m.battery_voltage = self.volts
        elif self.btype == 'mv':
            m = UInt16(data=int(round(self.volts * 1000)))
        else:
            m = BatteryState()
            m.voltage = self.volts
        self.batt_pub.publish(m)
        if self.jack is not None:
            self.jack_pub.publish(String(data=self.jack))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--robots', default='limo1,hiwonder1,hiwonder2,turtlebot1')
    ap.add_argument('--speed', type=float, default=1.0)
    args, _ = ap.parse_known_args(argv)
    rclpy.init()
    node = Node('fake_robot_stack')
    tfb = tf2_ros.TransformBroadcaster(node)
    robots = [FakeRobot(node, n, args.speed) for n in args.robots.split(',') if n]
    node.create_timer(0.05, lambda: [r.tick_fast(tfb) for r in robots])
    node.create_timer(1.0, lambda: [r.tick_slow() for r in robots])
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(node)
    print(f"[fake_stack] {', '.join(r.name for r in robots)}", flush=True)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
