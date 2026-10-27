#!/usr/bin/env python3
"""jack_server.py - ROS 2 node on limo2 that owns the screw jack (ESP32 + BTS7960).

2026-10-07. Standard ROS types only, so limo2 needs no RMF packages:
    /<ns>/jack_up     std_srvs/Trigger   full UP sequence   (CW 3.5 s @ 60 %)
    /<ns>/jack_down   std_srvs/Trigger   full DOWN sequence (CCW 3.3 s @ 60 %)
    /<ns>/jack_state  std_msgs/String    latched, 1 Hz + on change:
                      '0' DOWN | '1' UP | 'MOVING_UP' | 'MOVING_DOWN' | 'UNKNOWN' | 'OFFLINE'
                      (OFFLINE = ESP32 not reachable; the saved state is kept in the file)

Safety (see jack_state.py): UP only from 0, DOWN only from 1, state written before and after
every move, UNKNOWN after anything incomplete. Also refuses while the robot is moving
(/<ns>/odom). Holds jack.lock for its whole life, so jack_serial.py / jack_teleop.py
cannot drive the ESP32 at the same time. Keeps the serial port open (opening it reboots
the ESP32).

Run (robot env: rmw_zenoh client of the local router):
    python3 jack_server.py --ns limo2
Test from any zenoh0 terminal:
    ros2 service call /limo2/jack_up std_srvs/srv/Trigger
    ros2 topic echo /limo2/jack_state
"""

import argparse
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry

import jack_state as js
from jack_serial import Esp32Jack, JackError

MOVING_LINEAR = 0.02      # m/s  - above this the robot counts as moving
MOVING_ANGULAR = 0.05     # rad/s
ODOM_FRESH_S = 1.0        # odometry older than this is ignored (stack down = allowed)
SETTLE_S = 3.0            # RMF asks for the load right as the leg ends: wait this long for the robot to stop
RECONNECT_S = 5.0
PING_EVERY_S = 5        # idle health check of the ESP32 link
PING_MISSES = 3         # consecutive missed PONGs before the link counts as lost


class JackServer(Node):
    def __init__(self, ns, port, require_odom):
        super().__init__(f'{ns}_jack_server')
        self.ns = ns
        self.port = port
        self.require_odom = require_odom
        self.jack = None
        self.hw_lock = threading.Lock()       # one ESP32 conversation at a time
        self.busy = False
        self.ticks = 0
        self.ping_misses = 0
        self.last_published = None
        self.odom_t = 0.0
        self.odom_speed = (0.0, 0.0)

        self.src = f'{ns}_jack_server'
        js.recover(self.src)
        js.log('SERVER start', state=js.read_state(), src=self.src)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, f'/{ns}/jack_state', latched)

        move_group = MutuallyExclusiveCallbackGroup()     # services: one move at a time
        misc_group = MutuallyExclusiveCallbackGroup()     # state timer + odom keep running
        self.create_service(Trigger, f'/{ns}/jack_up',
                            lambda req, res: self._move('UP', res), callback_group=move_group)
        self.create_service(Trigger, f'/{ns}/jack_down',
                            lambda req, res: self._move('DOWN', res), callback_group=move_group)
        self.create_subscription(Odometry, f'/{ns}/odom', self._odom, qos_profile_sensor_data,
                                 callback_group=misc_group)
        self.create_timer(1.0, self._tick, callback_group=misc_group)
        self._connect()
        self._publish(force=True)
        self.get_logger().info(
            f'jack server up: /{ns}/jack_up, /{ns}/jack_down, /{ns}/jack_state '
            f'(saved state {js.read_state()}, ESP32 {"OK on " + self.jack.port if self.jack else "OFFLINE"})')

    # -- hardware ---------------------------------------------------------------
    def _connect(self):
        try:
            self.jack = Esp32Jack(self.port)
            js.log('ESP32 connected', port=self.jack.port, src=self.src)
        except (JackError, OSError) as e:
            if self.jack is None:
                self.get_logger().warn(f'ESP32 not available: {e} - retrying every {RECONNECT_S:.0f} s',
                                       throttle_duration_sec=30.0)
            self.jack = None

    def _drop(self, why):
        self.get_logger().error(f'ESP32 link lost: {why}')
        js.log('ESP32 lost', src=self.src, error=why)
        try:
            if self.jack:
                self.jack.ser.close()
        except Exception:
            pass
        self.jack = None

    # -- state ------------------------------------------------------------------
    def _state_text(self):
        return 'OFFLINE' if self.jack is None else js.read_state()

    def _publish(self, force=False):
        text = self._state_text()
        if force or text != self.last_published:
            self.get_logger().info(f'jack_state -> {text}')
        self.last_published = text
        self.pub.publish(String(data=text))

    def _tick(self):
        # Never wait for the hardware lock here: during a move it is held for ~3.5 s and
        # jack_state (MOVING_*) must keep publishing.
        self.ticks += 1
        if not self.busy and self.hw_lock.acquire(blocking=False):
            try:
                if self.jack is None:
                    if self.ticks % int(RECONNECT_S) == 0:
                        self._connect()
                elif self.ticks % PING_EVERY_S == 0:
                    # Notice a pulled cable while idle. One missed PONG is not a lost link
                    # (seen once on 2026-10-07 with no USB/ESP32 reset): only drop - and so
                    # re-open = reboot the ESP32 - after PING_MISSES in a row.
                    try:
                        self.jack.flush_input()
                        self.jack.ping()
                        self.ping_misses = 0
                    except Exception as e:
                        self.ping_misses += 1
                        self.get_logger().warn(f'ESP32 ping missed ({self.ping_misses}/{PING_MISSES}): {e}')
                        if self.ping_misses >= PING_MISSES:
                            self.ping_misses = 0
                            self._drop(str(e))
            finally:
                self.hw_lock.release()
        self._publish()

    def _odom(self, msg):
        t = msg.twist.twist
        self.odom_speed = (abs(t.linear.x) + abs(t.linear.y), abs(t.angular.z))
        self.odom_t = time.monotonic()

    def _motion_veto(self):
        # 2026-10-07 live test: the load request arrived while the robot was still braking at
        # the end of its leg (v=0.11 m/s) and was refused at once. Give it SETTLE_S to stop.
        end = time.monotonic() + SETTLE_S
        while True:
            if time.monotonic() - self.odom_t > ODOM_FRESH_S:
                return 'no fresh odometry - refusing (require_odom)' if self.require_odom else None
            lin, ang = self.odom_speed
            if lin <= MOVING_LINEAR and ang <= MOVING_ANGULAR:
                return None
            if time.monotonic() > end:
                return (f'robot still moving after {SETTLE_S:.0f}s (v={lin:.2f} m/s, '
                        f'w={ang:.2f} rad/s) - refusing')
            time.sleep(0.1)            # odom keeps arriving on the other callback group

    # -- services ---------------------------------------------------------------
    def _move(self, action, res):
        with self.hw_lock:
            if self.jack is None:
                self._connect()
            if self.jack is None:
                res.success, res.message = False, 'ESP32 OFFLINE - jack not reachable'
                js.log(f'{action} REFUSED', state=js.read_state(), src=self.src, reason=res.message)
                return res
            self.busy = True
            self._publish()
            try:
                new = js.run_sequence(self.jack, action, src='ros_service',
                                      before_move=self._motion_veto)
                res.success, res.message = True, f'{action} done, jack state {new}'
                self.get_logger().info(res.message)
            except RuntimeError as e:
                res.success, res.message = False, str(e)
                self.get_logger().warn(f'{action}: {e}')
                if 'failed' in str(e) or 'unexpected' in str(e):
                    self._drop(str(e))
            finally:
                self.busy = False
        self._publish()
        return res

    def shutdown(self):
        js.log('SERVER stop', state=js.read_state(), src=self.src)
        if self.jack is not None:
            self.jack.close()       # sends STOP


def main():
    ap = argparse.ArgumentParser(description='limo2 screw-jack ROS 2 server')
    ap.add_argument('--ns', default='limo2', help='robot namespace (default limo2)')
    ap.add_argument('--port', help='ESP32 serial port (default: auto, never the lidar)')
    ap.add_argument('--require-odom', action='store_true',
                    help='refuse to move when no fresh /<ns>/odom (default: allow)')
    a, ros_args = ap.parse_known_args()

    lock = js.JackLock(f'jack_server --ns {a.ns}')
    try:
        lock.acquire()
    except js.JackBusy as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 1

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = JackServer(a.ns, a.port, a.require_odom)
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock.release()
    return 0


if __name__ == '__main__':
    sys.exit(main())
