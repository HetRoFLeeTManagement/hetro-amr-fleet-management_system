#!/usr/bin/env python3
"""Fake RMF / dashboard on the laptop's local ROS graph - sends exactly what the real fleet adapters
(RobotClientAPI.py) and the dashboard (fleet_bridge.py) send to a robot:

  heartbeat   [--fleets a,b] [--seconds N]     /rmf_fleet_heartbeat  std_msgs/Header, 2 Hz, frame_id = fleet
  navigate    ROBOT X Y YAW_DEG [--cancel-after S] [--timeout S]
                                               /<r>/navigate_to_pose goal (frame 'map'), like RobotClientAPI.navigate()
  jack        ROBOT up|down                    /<r>/jack_up | jack_down  std_srvs/Trigger, like payload_handler.py
  initialpose ROBOT X Y YAW_DEG                /<r>/initialpose  (dashboard "set pose", sigma 0.5 m / 15 deg)
  goal_pose   ROBOT X Y YAW_DEG                /<r>/goal_pose    (dashboard manual goal)
  scenario    [--quick]                        full checked sequence against mock_agv (exit code 0 = all passed)

Run in a shell that sourced dds/env_localhost.sh (CycloneDDS on 127.0.0.1, domain 0).
"""

import argparse
import math
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Header
from std_srvs.srv import Trigger

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED', GoalStatus.STATUS_UNKNOWN: 'UNKNOWN'}
DEFAULT_FLEETS = 'limo1_fleet,limo2_fleet,hiwonder_fleet,turtlebot_fleet'


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class MockRmf(Node):
    def __init__(self, prefix=''):
        super().__init__('mock_rmf')
        self.prefix = prefix.rstrip('/')
        self._nav = {}
        self._pubs = {}
        self._hb_pub = self.create_publisher(Header, '/rmf_fleet_heartbeat', 10)
        self._hb_stop = threading.Event()

    def name(self, robot, leaf):
        return f'{self.prefix}/{robot}/{leaf}'

    # ---------------------------------------------------------------- heartbeat (P2 in RobotClientAPI)
    def start_heartbeat(self, fleets):
        def run():
            while not self._hb_stop.is_set():
                for f in fleets:
                    hb = Header()
                    hb.stamp = self.get_clock().now().to_msg()
                    hb.frame_id = f
                    self._hb_pub.publish(hb)
                time.sleep(0.5)
        threading.Thread(target=run, daemon=True).start()

    def stop_heartbeat(self):
        self._hb_stop.set()

    # ---------------------------------------------------------------- navigate (RobotClientAPI.navigate)
    def nav_client(self, robot):
        if robot not in self._nav:
            self._nav[robot] = ActionClient(self, NavigateToPose, self.name(robot, 'navigate_to_pose'))
        return self._nav[robot]

    def send_goal(self, robot, x, y, yaw_deg, wait_server=10.0):
        """-> goal handle (accepted), or None (rejected / no server)."""
        client = self.nav_client(robot)
        if not client.wait_for_server(timeout_sec=wait_server):
            self.get_logger().error(f'{self.name(robot, "navigate_to_pose")} server not available')
            return None
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        o = goal.pose.pose.orientation
        o.x, o.y, o.z, o.w = quat(math.radians(yaw_deg))
        gh = _wait_future(client.send_goal_async(goal), 10.0)
        if gh is None or not gh.accepted:
            return None
        return gh

    def result(self, gh, timeout=60.0):
        res = _wait_future(gh.get_result_async(), timeout)
        return 'TIMEOUT' if res is None else STATUS.get(res.status, str(res.status))

    def cancel(self, gh, timeout=10.0):
        return _wait_future(gh.cancel_goal_async(), timeout) is not None

    # ---------------------------------------------------------------- jack (payload_handler.py)
    def jack(self, robot, direction, timeout=30.0):
        cli = self.create_client(Trigger, self.name(robot, f'jack_{direction}'))
        if not cli.wait_for_service(timeout_sec=10.0):
            return False, 'service not available'
        res = _wait_future(cli.call_async(Trigger.Request()), timeout)
        return (False, 'no response') if res is None else (res.success, res.message)

    # ---------------------------------------------------------------- dashboard topics
    def _pub(self, topic, kind):
        if topic not in self._pubs:
            self._pubs[topic] = self.create_publisher(kind, topic, 10)
        return self._pubs[topic]

    def _wait_subscriber(self, pub, timeout=5.0):
        t0 = time.monotonic()
        while pub.get_subscription_count() == 0 and time.monotonic() - t0 < timeout:
            time.sleep(0.05)
        return pub.get_subscription_count() > 0

    def initialpose(self, robot, x, y, yaw_deg):
        pub = self._pub(self.name(robot, 'initialpose'), PoseWithCovarianceStamped)
        ok = self._wait_subscriber(pub)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        o = msg.pose.pose.orientation
        o.x, o.y, o.z, o.w = quat(math.radians(yaw_deg))
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25
        cov[35] = 0.06853891945
        msg.pose.covariance = cov
        pub.publish(msg)
        return ok

    def cancel_all_goals(self, robot, timeout=5.0):
        """What the dashboard E-STOP does: CancelGoal with a zero goal id + zero stamp = cancel every goal."""
        cli = self.create_client(CancelGoal, self.name(robot, 'navigate_to_pose') + '/_action/cancel_goal')
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        return _wait_future(cli.call_async(CancelGoal.Request()), timeout)

    def watch_status(self, robot):
        """Latest status of every goal on <robot>/navigate_to_pose: {goal uuid bytes: status}."""
        seen = {}
        self.create_subscription(GoalStatusArray, self.name(robot, 'navigate_to_pose') + '/_action/status',
                                 lambda m: seen.update({bytes(s.goal_info.goal_id.uuid): s.status for s in m.status_list}), 10)
        return seen

    def goal_pose(self, robot, x, y, yaw_deg):
        pub = self._pub(self.name(robot, 'goal_pose'), PoseStamped)
        ok = self._wait_subscriber(pub)
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = quat(math.radians(yaw_deg))
        pub.publish(msg)
        return ok


def _wait_future(fut, timeout):
    ev = threading.Event()
    fut.add_done_callback(lambda _f: ev.set())
    if not ev.wait(timeout):
        return None
    return fut.result()


# ==================================================================== scenario
class Scenario:
    def __init__(self, node: MockRmf):
        self.n = node
        self.results = []

    def check(self, name, ok, detail=''):
        self.results.append((name, bool(ok), detail))
        print(f"  {'PASS' if ok else 'FAIL'}  {name}{'  - ' + detail if detail else ''}", flush=True)

    def nav(self, robot, x, y, yaw, expect, cancel_after=None, timeout=30.0, label=None):
        t0 = time.monotonic()
        gh = self.n.send_goal(robot, x, y, yaw)
        if gh is None:
            self.check(label or f'{robot} navigate ({x}, {y}) -> {expect}', expect == 'REJECTED', 'goal rejected')
            return 'REJECTED'
        if cancel_after is not None:
            time.sleep(cancel_after)
            self.n.cancel(gh)
        status = self.n.result(gh, timeout)
        self.check(label or f'{robot} navigate ({x}, {y}) -> {expect}', status == expect,
                   f'got {status} in {time.monotonic() - t0:.1f} s')
        return status

    def run(self, quick=False):
        n = self.n
        print('== scenario: laptop talker (RMF -> VDA 5050 -> MQTT -> mock_agv)', flush=True)
        n.start_heartbeat(DEFAULT_FLEETS.split(','))
        time.sleep(1.5)                                   # let the talker receive the first states

        # 1. one RMF leg
        self.nav('limo1', 1.0, 2.9, 0.0, 'SUCCEEDED', label='1 limo1 one leg -> SUCCEEDED')
        # 2. a second leg from where it stopped
        self.nav('limo1', 1.0, 1.5, -90.0, 'SUCCEEDED', label='2 limo1 next leg -> SUCCEEDED')
        # 3. cancel while driving (RMF stop() / dashboard cancel)
        self.nav('hiwonder1', 4.0, 4.6, 0.0, 'CANCELED', cancel_after=0.6,
                 label='3 hiwonder1 cancel while driving -> CANCELED')
        # 4. preemption: a new goal replaces the running one
        gh_a = n.send_goal('turtlebot1', 5.0, 6.25, 0.0)
        time.sleep(0.6)
        gh_b = n.send_goal('turtlebot1', 0.5, 6.0, 90.0)
        ra = n.result(gh_a, 20) if gh_a else 'REJECTED'
        rb = n.result(gh_b, 30) if gh_b else 'REJECTED'
        self.check('4 turtlebot1 preempted goal -> ABORTED, new goal -> SUCCEEDED',
                   ra == 'ABORTED' and rb == 'SUCCEEDED', f'old {ra}, new {rb}')
        # 4b. RMF replaces a goal ~20 ms after sending it (seen live 2026-10-14: the new order was rejected because
        #     the robot had not reported the first one yet; and Nav2 aborted a goal sent during a cancel)
        gh_a = n.send_goal('limo1', 2.5, 1.5, 0.0)
        time.sleep(0.02)
        gh_b = n.send_goal('limo1', 1.0, 2.9, 90.0)
        ra = n.result(gh_a, 20) if gh_a else 'REJECTED'
        rb = n.result(gh_b, 30) if gh_b else 'REJECTED'
        self.check('4b limo1 goal replaced after 20 ms -> old ABORTED, new SUCCEEDED',
                   ra == 'ABORTED' and rb == 'SUCCEEDED', f'old {ra}, new {rb}')
        # 4c. RMF re-sends the same goal (heading 1 deg different) while it runs -> the running order is kept
        t0 = time.monotonic()
        gh_a = n.send_goal('hiwonder1', -1.0, 4.6, 180.0)
        time.sleep(0.4)
        gh_b = n.send_goal('hiwonder1', -1.0, 4.6, 179.0)
        ra = n.result(gh_a, 20) if gh_a else 'REJECTED'
        rb = n.result(gh_b, 30) if gh_b else 'REJECTED'
        self.check('4c hiwonder1 same goal re-sent -> old ABORTED, same order kept, SUCCEEDED',
                   ra == 'ABORTED' and rb == 'SUCCEEDED', f'old {ra}, new {rb} in {time.monotonic() - t0:.1f} s')
        # 5. limo2 delivery: drive, jack up, drive, jack down (payload_handler flow)
        self.nav('limo2', 1.0, 3.75, 0.0, 'SUCCEEDED', label='5a limo2 drive to pick-up -> SUCCEEDED')
        ok, msg = n.jack('limo2', 'up')
        self.check('5b limo2 jack_up (pick) -> success', ok, msg)
        ok, msg = n.jack('limo2', 'up')
        self.check('5c limo2 jack_up again (already loaded) -> refused', not ok, msg)
        self.nav('limo2', 2.0, 3.0, 0.0, 'SUCCEEDED', label='5d limo2 drive to drop-off -> SUCCEEDED')
        ok, msg = n.jack('limo2', 'down')
        self.check('5e limo2 jack_down (drop) -> success', ok, msg)
        # 6. jack refused while an order runs
        gh = n.send_goal('limo2', 6.0, 3.0, 0.0)
        time.sleep(0.5)
        ok, msg = n.jack('limo2', 'up')
        self.check('6 limo2 jack_up while driving -> refused (busy)', not ok and 'busy' in msg, msg)
        if gh:
            n.cancel(gh)
            n.result(gh, 15)
        # 7. navigation failure on the robot (FATAL error) -> ABORTED, then the next goal works
        self.nav('hiwonder2', 60.0, 5.4, 0.0, 'ABORTED', label='7a hiwonder2 unreachable goal -> ABORTED')
        self.nav('hiwonder2', 1.0, 5.4, -90.0, 'SUCCEEDED', label='7b hiwonder2 next goal after failure -> SUCCEEDED')
        # 8. dashboard topics
        self.check('8a hiwonder2 initialpose sent', n.initialpose('hiwonder2', 0.0, 5.4, -90.0))
        self.check('8b limo1 goal_pose sent', n.goal_pose('limo1', 0.0, 2.9, 180.0))
        # 8c. dashboard E-STOP on a goal_pose goal: cancel-all must stop it (it could not be cancelled before 2026-10-14)
        st = n.watch_status('hiwonder1')
        time.sleep(0.5)
        n.goal_pose('hiwonder1', -3.0, 4.6, 180.0)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5 and not any(v == GoalStatus.STATUS_EXECUTING for v in st.values()):
            time.sleep(0.1)
        running = any(v == GoalStatus.STATUS_EXECUTING for v in st.values())
        resp = n.cancel_all_goals('hiwonder1')
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8 and not any(v == GoalStatus.STATUS_CANCELED for v in st.values()):
            time.sleep(0.1)
        self.check('8c hiwonder1 goal_pose then E-STOP cancel-all -> CANCELED',
                   running and resp is not None and any(v == GoalStatus.STATUS_CANCELED for v in st.values()),
                   f'executing {running}, cancel answered {resp is not None}, statuses {sorted(set(st.values()))}')
        time.sleep(3.0)
        if not quick:
            # 9. robot never accepts the order -> ABORTED after order_accept_s (5 s)
            self.nav('turtlebot1', -99.0, 6.25, 0.0, 'ABORTED', timeout=20,
                     label='9 turtlebot1 order never accepted -> ABORTED (timeout)')
            # 10. robot that is not online -> goal rejected at once
            self.nav('ghost1', 1.0, 1.0, 0.0, 'REJECTED', label='10 ghost1 (offline robot) -> goal REJECTED')
        n.stop_heartbeat()
        passed = sum(1 for _, ok, _ in self.results if ok)
        print(f'== {passed}/{len(self.results)} checks passed', flush=True)
        return passed == len(self.results)


# ==================================================================== CLI
def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--prefix', default='', help='ROS prefix of the bridge (e.g. /vda)')
    sub = ap.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('heartbeat')
    s.add_argument('--fleets', default=DEFAULT_FLEETS)
    s.add_argument('--seconds', type=float, default=10.0)
    for name in ('navigate', 'initialpose', 'goal_pose'):
        s = sub.add_parser(name)
        s.add_argument('robot')
        s.add_argument('x', type=float)
        s.add_argument('y', type=float)
        s.add_argument('yaw_deg', type=float)
        if name == 'navigate':
            s.add_argument('--cancel-after', type=float, default=None)
            s.add_argument('--timeout', type=float, default=60.0)
    s = sub.add_parser('jack')
    s.add_argument('robot')
    s.add_argument('direction', choices=['up', 'down'])
    s = sub.add_parser('scenario')
    s.add_argument('--quick', action='store_true', help='skip the slow timeout checks')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(['x'] + argv)[1:])

    rclpy.init(args=argv)
    node = MockRmf(args.prefix)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()
    rc = 0
    try:
        if args.cmd == 'heartbeat':
            node.start_heartbeat(args.fleets.split(','))
            print(f'heartbeat for {args.fleets} at 2 Hz for {args.seconds:.0f} s', flush=True)
            time.sleep(args.seconds)
        elif args.cmd == 'navigate':
            gh = node.send_goal(args.robot, args.x, args.y, args.yaw_deg)
            if gh is None:
                print('goal REJECTED')
                rc = 2
            else:
                print('goal accepted', flush=True)
                if args.cancel_after is not None:
                    time.sleep(args.cancel_after)
                    node.cancel(gh)
                    print('cancel requested', flush=True)
                status = node.result(gh, args.timeout)
                print(f'result: {status}')
                rc = 0 if status in ('SUCCEEDED', 'CANCELED') else 1
        elif args.cmd == 'jack':
            ok, msg = node.jack(args.robot, args.direction)
            print(f"jack {args.direction}: {'OK' if ok else 'FAILED'} - {msg}")
            rc = 0 if ok else 1
        elif args.cmd == 'initialpose':
            print('sent' if node.initialpose(args.robot, args.x, args.y, args.yaw_deg) else 'sent (no subscriber seen)')
        elif args.cmd == 'goal_pose':
            print('sent' if node.goal_pose(args.robot, args.x, args.y, args.yaw_deg) else 'sent (no subscriber seen)')
            time.sleep(0.5)
        elif args.cmd == 'scenario':
            rc = 0 if Scenario(node).run(args.quick) else 1
    finally:
        # stop the executor thread BEFORE destroying the node (else a teardown race can abort the process)
        ex.shutdown(timeout_sec=2.0)
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
