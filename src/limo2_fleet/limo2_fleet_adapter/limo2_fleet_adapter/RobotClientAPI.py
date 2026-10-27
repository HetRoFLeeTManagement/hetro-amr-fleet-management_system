# Copyright 2021 Open Source Robotics Foundation, Inc.
# Baseline: user's Isaac-Sim EasyFullControl RobotAPI (iw_hub) — adapted for
# PHYSICAL AgileX Limo Pro fleet (limo_1 / limo_2 namespaces, ROS2 Foxy robots).
#
# PHYSICAL-HARDWARE CHANGES vs sim baseline (each verified):
#  [P1] battery_soc(): real BMS read-through from /{name}/limo_status
#       (limo_msgs/LimoStatus.battery_voltage — field verified in
#       agilexrobotics/limo_ros2 foxy branch). RMF READS the value; it does
#       not estimate (config: account_for_battery_drain: false).
#  [P2] Heartbeat publisher /rmf_fleet_heartbeat @2 Hz. Robot-side
#       rmf_watchdog.py halts a robot (cancels its Nav2 goal) if this
#       heartbeat disappears mid-motion  -> "no blind driving on last
#       trajectory" safety rule.
#  [P3] amcl_pose subscription QoS UNCHANGED and verified correct:
#       Foxy nav2_amcl publishes TRANSIENT_LOCAL + RELIABLE
#       (nav2_amcl/src/amcl_node.cpp L1281). Latched last pose arrives even
#       if the robot localized before the adapter started.
#  [P4] navigate(): non-blocking server wait shortened (2 s). On a healthy
#       LAN the namespaced Nav2 action server is discovered instantly;
#       blocking RMF's callback thread 5 s (sim value) delays negotiation.
#  [P5] SINGLE-DISTRO FLEET: robots run ROS2 Humble inside Docker on the
#       Orin (host 20.04 untouched), adapter runs in a Humble container on
#       the workstation. This eliminates the verified Foxy<->Humble
#       NavigateToPose feedback mismatch (Humble adds
#       estimated_time_remaining) that breaks cross-distro action clients.
#       limo_msgs (for LimoStatus) is built inside the adapter container.
#  [P6] RACE-HARDENED COMMAND CORE (ported from the final WORKING sim API,
#       proven against the 50 ms phantom-leg cascade in error1.txt):
#       - per-robot monotonic _cmd_id tags every navigate/stop;
#         callbacks from superseded goals are ignored (stale-cancel race).
#       - completion is set ONLY on GoalStatus.STATUS_SUCCEEDED.
#         CANCELED/ABORTED leave it False -> RMF replans on its own.
#       - is_command_completed additionally gates on distance-to-dest
#         (GATE_M). Tolerance stack, do not reorder:
#             Nav2 xy 0.15  <  RMF merge 0.25  <  API gate 0.30
#  [J1] (2026-10-07, limo2 fleet) SCREW JACK client: jack_server.py on the robot offers
#       /<robot>/jack_up, /<robot>/jack_down (std_srvs/Trigger) and a latched
#       /<robot>/jack_state (std_msgs/String: 0 DOWN, 1 UP, MOVING_*, UNKNOWN, OFFLINE).
#       Calls are call_async + callback: this node spins on ONE thread, a blocking
#       3.5 s call would freeze pose updates and Nav2 callbacks for the whole fleet.

import math
import time
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Header, String              # J1
from std_srvs.srv import Trigger                     # J1
from nav2_msgs.action import NavigateToPose          # humble — single-distro fleet (P5)
from limo_msgs.msg import LimoStatus                 # P1
from rclpy.executors import SingleThreadedExecutor
from tf2_ros import Buffer, TransformListener       # T1: live pose from TF
from action_msgs.msg import GoalStatus            # P6: SUCCEEDED-only completion

# ---- P1: BMS voltage -> state-of-charge mapping (3S Li battery, OEM 12.6 V / 2 A charger, manual 2.1.2). Discharge cut-off 8.25 V;
# V_EMPTY=9.9 (3.3 V/cell) is a safe floor well above it. Tune after one
# logged full discharge.
V_FULL = 12.6
V_EMPTY = 9.9

# P6: completion distance gate - must stay ABOVE Nav2 xy tol (0.15, verified on
# both robots' active goal_checker) and the RMF merge radius (0.25). Below
# either value the fleet deadlocks.
GATE_M = 0.30

# R1 (2026-09-30): Nav2 ABORTs are often transient (BT recovery hiccup, someone in
# the way). Re-send the SAME goal this many times, this far apart, before leaving the
# leg to RMF - RMF's own replan after an abort took minutes on 2026-09-30, or never came.
MAX_ABORT_RETRIES = 3
LOST_GOAL_S = 15.0       # L1: running goal without feedback this long = lost with its server
ABORT_RETRY_DELAY_S = 1.0

# J1: jack_server publishes jack_state at 1 Hz; older than this = server not heard from.
JACK_STATE_MAX_AGE_S = 5.0


def euler_from_quaternion(x, y, z, w):
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    return math.atan2(t3, t4)


def quaternion_from_euler(ai, aj, ak):
    ai /= 2.0
    aj /= 2.0
    ak /= 2.0
    ci = math.cos(ai)
    si = math.sin(ai)
    cj = math.cos(aj)
    sj = math.sin(aj)
    ck = math.cos(ak)
    sk = math.sin(ak)
    cc = ci * ck
    cs = ci * sk
    sc = si * ck
    ss = si * sk
    return [cj * sc - sj * cs, cj * ss + sj * cc,
            cj * cs - sj * sc, cj * cc + sj * ss]


class RobotAPI(Node):
    def __init__(self, config_yaml, use_sim_time=False):
        super().__init__('limo2_client_api')
        if use_sim_time:
            self.set_parameters([rclpy.parameter.Parameter(
                'use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
        self._lock = threading.Lock()

        topics_cfg = config_yaml.get('robot_ros_topics', {})
        fleet_dict = config_yaml.get('rmf_fleet', {})
        self._fleet_name = fleet_dict.get('name', 'unknown_fleet')
        robots_dict = fleet_dict.get('robots', {})
        self.robot_names = list(robots_dict.keys())

        self.positions = {}
        self.covariances = {}
        self.maps = {}
        self.batteries = {}                    # P1
        self.nav_clients = {}
        self.initial_pose_pubs = {}
        self.command_completed = {}
        self.goal_handles = {}
        self._cmd_id = {}                  # P6
        self._dest = {}                    # P6
        self._last_goal = {}               # R1
        self._retries = {}                 # R1
        self._fb_t = {}                    # L1: last feedback time of the running goal
        self._needs_replan = {}              # G2

        for name in self.robot_names:
            self.positions[name] = None
            self.covariances[name] = 0.0
            self.batteries[name] = None        # unknown until first BMS msg
            self.maps[name] = robots_dict.get(name, {}).get('initial_map', 'L1')
            self.command_completed[name] = True
            self._cmd_id[name] = 0         # P6
            self._dest[name] = None        # P6

        # P3: matches Foxy nav2_amcl publisher QoS (verified) — keep.
        amcl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        for name in self.robot_names:
            self.create_subscription(
                PoseWithCovarianceStamped, f'/{name}/amcl_pose',
                lambda msg, n=name: self._pose_callback(msg, n), amcl_qos)
            # Config-driven, was hardcoded f'/{name}_status'. That BLOCKED THE
            # WHOLE FLEET: Limo 1 publishes /limo1/status, so the BMS message
            # never arrived, get_data() returned None forever, and the
            # pre-registration wait loop below runs BEFORE adapter.start() -
            # so Limo 2 could never register either.
            status_topic = topics_cfg.get(name, {}).get(
                'status', f'/{name}_status')
            self.get_logger().info(
                f'[{name}] status topic: {status_topic}')
            self.create_subscription(
                LimoStatus, status_topic,
                lambda msg, n=name: self._status_callback(msg, n), 10)
            self.nav_clients[name] = ActionClient(
                self, NavigateToPose, f'/{name}/navigate_to_pose')
            self.initial_pose_pubs[name] = self.create_publisher(
                PoseWithCovarianceStamped, f'/{name}/initialpose', 10)

        # J1: screw-jack clients (robots listed in payload_handler.jack_robots)
        ph_cfg = config_yaml.get('payload_handler', {}) or {}
        self.jack_robots = list(ph_cfg.get('jack_robots', []) or [])
        self._jack_states = {}
        self._jack_clients = {}
        for name in self.jack_robots:
            self._jack_states[name] = None
            self._jack_clients[name] = {
                'UP': self.create_client(Trigger, f'/{name}/jack_up'),
                'DOWN': self.create_client(Trigger, f'/{name}/jack_down')}
            self.create_subscription(
                String, f'/{name}/jack_state',
                lambda msg, n=name: self._jack_state_callback(msg, n), amcl_qos)
            self.get_logger().info(f'[{name}] jack: /{name}/jack_up, /{name}/jack_down, /{name}/jack_state')

        # P2: fleet heartbeat consumed by per-robot rmf_watchdog.py
        self._hb_pub = self.create_publisher(Header, '/rmf_fleet_heartbeat', 10)
        self.create_timer(0.5, self._publish_heartbeat)

        # T1 (2026-09-29): POSITION FROM TF, not /amcl_pose. amcl_pose is only
        # published when AMCL runs a filter update (every update_min_d/_a of motion:
        # 5 cm on the Limos, 10 cm on the Hiwonders), so between updates the 10 Hz
        # RMF loop re-read a pose 0.2-0.35 s old, and once the robot stopped the
        # "leg done" distance gate was judged on a pose up to update_min_d stale.
        # map -> base is AMCL's correction composed with the 30 Hz EKF odometry, so
        # it is always current. amcl_pose is still used for the covariance gate and
        # as the fallback if TF is unavailable.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.base_frames = {
            n: topics_cfg.get(n, {}).get('base_frame', f'{n}_base_footprint')
            for n in self.robot_names}
        for n, f in self.base_frames.items():
            self.get_logger().info(f'[{n}] pose from TF map -> {f}')

        self.custom_executor = SingleThreadedExecutor()
        self.custom_executor.add_node(self)
        self.spin_thread = threading.Thread(
            target=self.custom_executor.spin, daemon=True)
        self.spin_thread.start()

    # ------------------------------------------------------------------ P2
    def _publish_heartbeat(self):
        hb = Header()
        hb.stamp = self.get_clock().now().to_msg()
        # Fleet-scoped on purpose. Every fleet adapter publishes to the SAME
        # /rmf_fleet_heartbeat topic, so a constant frame_id meant one fleet's
        # adapter kept another fleet's watchdogs armed: kill the hiwonder
        # adapter while the limo adapter runs and hiwonder's dead-man switch
        # never fires. The watchdog filters on this value.
        hb.frame_id = self._fleet_name
        self._hb_pub.publish(hb)

    # ---------------------------------------------------------------- poses
    def _pose_callback(self, msg, robot_name):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        cov0 = msg.pose.covariance[0]
        with self._lock:
            self.positions[robot_name] = [x, y, yaw]
            self.covariances[robot_name] = cov0

    # ------------------------------------------------------------------ P1
    def _status_callback(self, msg, robot_name):
        v = msg.battery_voltage
        soc = (v - V_EMPTY) / (V_FULL - V_EMPTY)
        soc = max(0.0, min(1.0, soc))
        with self._lock:
            self.batteries[robot_name] = soc

    def battery_soc(self, robot_name: str):
        with self._lock:
            return self.batteries.get(robot_name, None)

    # --------------------------------------------------------------- getters
    def _tf_position(self, robot_name: str):
        """T1: [x, y, yaw] of the robot in map from TF, or None if missing/stale."""
        try:
            t = self.tf_buffer.lookup_transform(
                'map', self.base_frames[robot_name], rclpy.time.Time())
        except Exception:
            return None
        age = (self.get_clock().now() - rclpy.time.Time.from_msg(
            t.header.stamp)).nanoseconds / 1e9
        if age > 1.0:          # robot stack gone / link down: do not report a frozen pose
            return None
        q = t.transform.rotation
        return [t.transform.translation.x, t.transform.translation.y,
                euler_from_quaternion(q.x, q.y, q.z, q.w)]

    def position(self, robot_name: str):
        p = self._tf_position(robot_name)
        if p is not None:
            return p
        with self._lock:
            return self.positions.get(robot_name, None)   # fallback: last amcl_pose

    def pose_covariance(self, robot_name: str):
        with self._lock:
            return self.covariances.get(robot_name, 0.0)

    def map(self, robot_name: str):
        with self._lock:
            return self.maps.get(robot_name, None)

    def is_command_completed(self, robot_name: str) -> bool:
        with self._lock:
            done = self.command_completed.get(robot_name, False)
            dest = self._dest.get(robot_name)
        pos = self.position(robot_name)        # T1: live TF pose (lock-free getter)
        if not done:
            return False
        if dest is None or pos is None:
            return done
        return math.hypot(pos[0] - dest[0], pos[1] - dest[1]) < GATE_M  # P6

    # L1 (2026-10-14) ----------------------------------------------------------------------------
    def _feedback(self, robot_name):
        with self._lock:
            if robot_name in self._fb_t:
                self._fb_t[robot_name] = time.monotonic()

    def check_goal_alive(self, robot_name):
        """L1: the navigate_to_pose server sends feedback while a goal runs (VDA 5050 bridge: every
        0.5 s). None for LOST_GOAL_S = the server went away with our goal (bridge crash / restart,
        seen live 2026-10-14: the robot halted, the leg waited forever) - no result will ever come,
        so handle it as ABORTED: R1 re-sends the goal to the restarted server, G2 asks for a replan."""
        from types import SimpleNamespace
        with self._lock:
            t = self._fb_t.get(robot_name)
            if t is None or time.monotonic() - t < LOST_GOAL_S:
                return
            cmd_id = self._cmd_id.get(robot_name)
            self.goal_handles.pop(robot_name, None)
        self.get_logger().warn(
            f'[{robot_name}] no navigate_to_pose feedback for {LOST_GOAL_S:.0f} s (cmd {cmd_id}) - '
            f'goal lost with its server, handling as ABORTED')
        self._goal_result_callback(SimpleNamespace(result=lambda: SimpleNamespace(status=GoalStatus.STATUS_ABORTED)),
                   robot_name, cmd_id)

    def get_data(self, robot_name: str):
        map_str = self.map(robot_name)
        position = self.position(robot_name)
        battery_soc = self.battery_soc(robot_name)
        # Returns None until BOTH a real pose AND a real BMS reading exist —
        # a physical robot is never registered with fabricated state.
        if map_str is None or position is None or battery_soc is None:
            return None
        return RobotUpdateData(robot_name, map_str, position, battery_soc)

    # ------------------------------------------------------------- commands
    def navigate(self, robot_name: str, pose, map_name: str, speed_limit=0.0,
                 _retry=False):
        if robot_name not in self.nav_clients:
            return False
        with self._lock:
            self._cmd_id[robot_name] += 1                     # P6
            self._fb_t.pop(robot_name, None)                   # L1
            cmd_id = self._cmd_id[robot_name]
            self.command_completed[robot_name] = False
            self._dest[robot_name] = (pose[0], pose[1])       # P6
            self._last_goal[robot_name] = (pose, map_name, speed_limit)   # R1
            if not _retry:
                self._retries[robot_name] = 0                      # R1: fresh leg

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = pose[0]
        goal_msg.pose.pose.position.y = pose[1]
        quat = quaternion_from_euler(0.0, 0.0, pose[2])
        goal_msg.pose.pose.orientation.x = quat[0]
        goal_msg.pose.pose.orientation.y = quat[1]
        goal_msg.pose.pose.orientation.z = quat[2]
        goal_msg.pose.pose.orientation.w = quat[3]

        client = self.nav_clients[robot_name]
        server_ready = False
        for _ in range(4):                      # P4: 2 s max, was 5 s
            if client.server_is_ready():
                server_ready = True
                break
            time.sleep(0.5)
        if not server_ready:
            with self._lock:
                self.command_completed[robot_name] = True
            self.get_logger().error(
                f'[{robot_name}] navigate_to_pose server not ready — '
                f'is the namespaced Nav2 stack up on the robot?')
            return False

        send_goal_future = client.send_goal_async(
            goal_msg, feedback_callback=lambda _fb, n=robot_name: self._feedback(n))   # L1
        send_goal_future.add_done_callback(
            lambda future, n=robot_name, c=cmd_id:
                self._goal_response_callback(future, n, c))
        return True

    def _goal_response_callback(self, future, robot_name, cmd_id):
        with self._lock:
            if cmd_id != self._cmd_id.get(robot_name):        # P6: stale
                return
        goal_handle = future.result()
        if not goal_handle.accepted:                         # L2 (2026-10-14)
            # Rejected = the server is up but the robot is not ready (VDA 5050 bridge: robot offline or
            # just reconnecting). Nothing else would ever finish or replan this leg (seen live: robot parked
            # for minutes) - handle it like ABORTED: R1 re-sends it, then G2 asks RMF to replan.
            self.get_logger().error(
                f'[{robot_name}] goal REJECTED (cmd {cmd_id}) - handling as ABORTED (retry / replan)')
            from types import SimpleNamespace
            self._goal_result_callback(SimpleNamespace(result=lambda: SimpleNamespace(status=GoalStatus.STATUS_ABORTED)),
                       robot_name, cmd_id)
            return
        with self._lock:
            self.goal_handles[robot_name] = goal_handle
            self._fb_t[robot_name] = time.monotonic()   # L1: goal running
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda future, n=robot_name, c=cmd_id:
                self._goal_result_callback(future, n, c))

    def _goal_result_callback(self, future, robot_name, cmd_id):
        with self._lock:
            if cmd_id != self._cmd_id.get(robot_name):        # P6: stale
                return                       # result of a superseded goal
        with self._lock:
            self._fb_t.pop(robot_name, None)                   # L1: goal over
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED and self._far_from_dest(robot_name):   # G1
            # Nav2 can report a PREEMPTED goal as reached while the robot is still on the old
            # one (stateful goal checker, 2026-10-04: limo2 "reached" 1.5 m short and the
            # leg then hung forever). Treat it as an abort so R1 re-sends the goal.
            self.get_logger().warn(
                f'[{robot_name}] Nav2 says SUCCEEDED but robot is not at the destination '
                f'(cmd {cmd_id}) - treating as ABORTED')
            status = GoalStatus.STATUS_ABORTED
        if status == GoalStatus.STATUS_SUCCEEDED:
            with self._lock:
                self.command_completed[robot_name] = True
        else:
            if status == GoalStatus.STATUS_ABORTED:                   # R1
                with self._lock:
                    n = self._retries.get(robot_name, 0)
                    goal = self._last_goal.get(robot_name)
                    if goal is not None and n < MAX_ABORT_RETRIES:
                        self._retries[robot_name] = n + 1
                    else:
                        goal = None
                if goal is not None:
                    self.get_logger().warn(
                        f'[{robot_name}] Nav2 ABORTED (cmd {cmd_id}) - re-sending the same '
                        f'goal, retry {n + 1}/{MAX_ABORT_RETRIES} in {ABORT_RETRY_DELAY_S * 2 ** n:.0f} s')
                    # back-off 1, 2, 4 s (2026-10-14): an offline robot was retried ~1/s (121 rejections in 2 min)
                    t = threading.Timer(ABORT_RETRY_DELAY_S * 2 ** n, self._retry_goal,
                                        args=(robot_name, cmd_id, goal))
                    t.daemon = True
                    t.start()
                    return
            if status == GoalStatus.STATUS_ABORTED:                   # G2
                with self._lock:
                    self._needs_replan[robot_name] = True
                self.get_logger().warn(
                    f'[{robot_name}] retries exhausted (cmd {cmd_id}) - asking RMF to replan')
            # CANCELED (4) / ABORTED (6): stay False. RMF's own
            # too-far-from-path / delay watchdogs issue the replan.
            self.get_logger().warn(
                f'[{robot_name}] Nav2 goal ended status={status} '
                f'(cmd {cmd_id}) — not marking complete.')

    def _retry_goal(self, robot_name, cmd_id, goal):
        """R1: re-send the aborted goal unless RMF has moved on (new leg / stop)."""
        with self._lock:
            if cmd_id != self._cmd_id.get(robot_name):
                return
        self.navigate(robot_name, goal[0], goal[1], goal[2], _retry=True)

    def _far_from_dest(self, robot_name):
        """G1: True if the robot is measurably not at the current leg's destination."""
        with self._lock:
            dest = self._dest.get(robot_name)
        pos = self.position(robot_name)
        if dest is None or pos is None:
            return False
        return math.hypot(pos[0] - dest[0], pos[1] - dest[1]) > GATE_M

    def consume_replan(self, robot_name):
        """G2: True once after the robot's retries were exhausted."""
        with self._lock:
            return self._needs_replan.pop(robot_name, False)

    def stop(self, robot_name: str):
        with self._lock:
            self._cmd_id[robot_name] += 1     # P6: invalidate ALL pending cbs
            self.command_completed[robot_name] = False
            handle = self.goal_handles.pop(robot_name, None)
            self._fb_t.pop(robot_name, None)                   # L1
        if handle is not None:
            cancel_future = handle.cancel_goal_async()
            cancel_future.add_done_callback(
                lambda future, n=robot_name: self._cancel_done_callback(future, n))
        return True

    def _cancel_done_callback(self, future, robot_name):
        pass

    # ----------------------------------------------------------------- J1 jack
    def _jack_state_callback(self, msg, robot_name):
        with self._lock:
            self._jack_states[robot_name] = (msg.data, time.monotonic())

    def jack_state(self, robot_name, max_age=JACK_STATE_MAX_AGE_S):
        """'0' / '1' / 'MOVING_UP' / 'MOVING_DOWN' / 'UNKNOWN' / 'OFFLINE', or None when
        the jack server has not been heard from within max_age seconds."""
        with self._lock:
            entry = self._jack_states.get(robot_name)
        if entry is None or time.monotonic() - entry[1] > max_age:
            return None
        return entry[0]

    def jack_call(self, robot_name, action, done_cb):
        """Start the full 'UP' / 'DOWN' sequence; done_cb(ok: bool, message: str) is called
        later on this node's executor thread. Never blocks."""
        client = self._jack_clients.get(robot_name, {}).get(action)
        if client is None:
            done_cb(False, f'{robot_name} has no jack ({action})')
            return
        if not client.service_is_ready():
            done_cb(False, f'{client.srv_name} not reachable - is jack_server running on {robot_name}?')
            return

        def finished(future):
            try:
                res = future.result()
                done_cb(bool(res.success), res.message)
            except Exception as e:                        # noqa: BLE001 - report, never raise
                done_cb(False, f'{client.srv_name} call failed: {e}')
        client.call_async(Trigger.Request()).add_done_callback(finished)


class RobotUpdateData:
    def __init__(self, robot_name: str, map: str, position: list,
                 battery_soc: float, requires_replan: bool = None):
        self.robot_name = robot_name
        self.position = position
        self.map = map
        self.battery_soc = battery_soc
        self.requires_replan = requires_replan
