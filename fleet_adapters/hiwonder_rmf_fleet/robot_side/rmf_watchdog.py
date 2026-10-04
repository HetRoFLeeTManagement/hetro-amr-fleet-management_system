#!/usr/bin/env python3
"""rmf_watchdog.py - robot-side dead-man switch for an Open-RMF fleet.

Written 2026-09-13. The Limo and Hiwonder RobotClientAPIs have both referenced
a "robot-side rmf_watchdog.py" in their headers for weeks, but no such file
existed anywhere in the workspace. This is that file.

THE RULE IT ENFORCES: no blind driving on the last trajectory.

The fleet adapter publishes std_msgs/Header on /rmf_fleet_heartbeat at 2 Hz.
If that heartbeat stops - adapter crashed, workstation died, Wi-Fi dropped -
the robot is still holding a Nav2 goal and will happily keep driving the rest
of a path that RMF is no longer deconflicting. Another robot may be doing the
same. This node halts it.

ON HEARTBEAT LOSS:
  1. cancel every goal on <ns>/navigate_to_pose  (stops controller_server)
  2. publish zero Twist on <ns>/cmd_vel at 20 Hz (overrides anything still
     being emitted, and the chassis driver's own velocity_timeout then holds
     it stopped)

ARMING - deliberate design choice:
  The watchdog arms only AFTER it has seen its first heartbeat. Before that it
  does nothing. Without this, running the robot standalone (teleop, mapping,
  bare Nav2 with no RMF) would be impossible: the watchdog would see no
  heartbeat, conclude the adapter is dead and pin cmd_vel to zero forever.

Usage:
    python3 rmf_watchdog.py --ns hiwonder1 --fleet hiwonder_fleet
    python3 rmf_watchdog.py --ns limo1 --fleet limo_fleet --timeout 3.0
"""

import argparse
import sys

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import Header
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from action_msgs.srv import CancelGoal
from unique_identifier_msgs.msg import UUID


class RmfWatchdog(Node):
    def __init__(self, ns, fleet, timeout, halt_rate):
        super().__init__('rmf_watchdog')
        self.ns = ns.strip('/')
        self.fleet = fleet
        self.timeout = timeout
        self.armed = False          # becomes True on the first heartbeat
        self.halting = False
        self.last_hb = None

        self.create_subscription(
            Header, '/rmf_fleet_heartbeat', self._hb_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, f'/{self.ns}/cmd_vel', 10)
        self.nav = ActionClient(
            self, NavigateToPose, f'/{self.ns}/navigate_to_pose')
        self._cancel_cli = None

        self.create_timer(0.1, self._check)               # 10 Hz supervision
        self.create_timer(1.0 / halt_rate, self._emit_halt)

        self.get_logger().info(
            f"rmf_watchdog up for '{self.ns}' (fleet '{fleet}'): timeout "
            f"{timeout:.1f} s, halting /{self.ns}/cmd_vel. Accepting ONLY "
            f"heartbeats stamped frame_id=='{fleet}'. Waiting for the first "
            f"one before arming.")

    def _hb_cb(self, msg):
        # Every fleet adapter publishes to this one topic, so a heartbeat from
        # ANOTHER fleet must not keep this robot armed. The adapter stamps
        # frame_id with its fleet name; ignore anything else.
        if self.fleet and msg.frame_id != self.fleet:
            return
        self.last_hb = self.get_clock().now()
        if not self.armed:
            self.armed = True
            self.get_logger().info("heartbeat seen - watchdog ARMED")
        if self.halting:
            self.halting = False
            self.get_logger().warn("heartbeat RESTORED - releasing halt")

    def _age(self):
        if self.last_hb is None:
            return None
        return (self.get_clock().now() - self.last_hb).nanoseconds / 1e9

    def _check(self):
        if not self.armed:
            return
        age = self._age()
        if age is not None and age > self.timeout and not self.halting:
            self.halting = True
            self.get_logger().error(
                f"HEARTBEAT LOST ({age:.1f}s > {self.timeout:.1f}s) - "
                f"cancelling Nav2 goal and halting {self.ns}")
            try:
                self._cancel_all()
            except Exception as e:
                # Never let a cancel failure stop the cmd_vel halt - that is
                # the part that actually keeps the robot from moving.
                self.get_logger().warn(
                    f"goal cancel failed ({e}); cmd_vel halt still active")

    def _cancel_all(self):
        """Cancel every goal on the Nav2 action server.

        A zero goal_id with a zero stamp is the action-protocol wildcard for
        "cancel all goals", so this works without tracking goal handles - the
        watchdog never sees the goals the fleet adapter sent.
        """
        if self._cancel_cli is None:
            self._cancel_cli = self.create_client(
                CancelGoal,
                f'/{self.ns}/navigate_to_pose/_action/cancel_goal')
        if not self._cancel_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn(
                "cancel_goal service unavailable - cmd_vel halt only")
            return
        req = CancelGoal.Request()
        req.goal_info.goal_id = UUID(uuid=[0] * 16)   # zero UUID = ALL goals
        self._cancel_cli.call_async(req)
        self.get_logger().warn("cancel_goal(ALL) sent to Nav2")

    def _emit_halt(self):
        if self.halting:
            self.cmd_pub.publish(Twist())   # all-zero == stop


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ns', required=True,
                   help='robot namespace, e.g. hiwonder1 / limo1')
    p.add_argument('--fleet', required=True,
                   help="fleet name this robot belongs to, matching "
                        "rmf_fleet.name in the fleet config "
                        "(e.g. hiwonder_fleet / limo_fleet). Heartbeats from "
                        "other fleets are ignored.")
    p.add_argument('--timeout', type=float, default=3.0,
                   help='seconds without a heartbeat before halting')
    p.add_argument('--halt-rate', type=float, default=20.0,
                   help='Hz at which zero cmd_vel is republished while halted')
    args = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = RmfWatchdog(args.ns, args.fleet, args.timeout, args.halt_rate)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        # 2026-09-14: rclpy's own default SIGINT handler can shut the context
        # down WHILE rclpy.spin() is blocked waiting on callbacks. Depending
        # on timing that surfaces as KeyboardInterrupt OR (observed on both
        # hiwonder1 and hiwonder2 during a plain SIGINT stop) as
        # ExternalShutdownException raised out of the executor's wait loop.
        # Both are the normal, requested-shutdown path here, not an error.
        pass
    finally:
        # rclpy.init() installs its own default SIGINT handler, which can
        # already call context.shutdown() before this finally block runs
        # (observed on hiwonder2: a plain SIGINT during a normal stop crashed
        # the watchdog with "rcl_shutdown already called on the given
        # context", leaving the robot with no heartbeat safety net at all).
        # try_shutdown() is the idempotent form - shuts down only if the
        # context isn't already down, so it can never double-fire here.
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
