# RobotClientAPI.py - ROS 2 bridge for the Hiwonder MentorPi fleet (EasyFullControl)
#
# Rewritten 2026-09-13 against the LIVE robot (hiwonder1, 192.168.0.106).
#
# WHAT WAS WRONG WITH THE PREVIOUS VERSION - it could never have worked:
#  [B1] It subscribed to the battery topic as sensor_msgs/BatteryState.
#       The topic is std_msgs/UInt16. A type mismatch means the subscription
#       never matches, no message ever arrives, get_data() returns None
#       forever, and the pre-registration wait loop in fleet_adapter.py spins
#       for ever. Because that loop runs BEFORE adapter.start(), hiwonder2
#       would never register either - one wrong type stalls the whole fleet.
#       (Same failure shape as the Limo fleet's hardcoded /{name}_status bug.)
#  [B2] Topic names were hardcoded. They now come from `robot_ros_topics` in
#       the fleet config, so a robot whose namespace differs cannot silently
#       break the fleet.
#
# BATTERY UNITS - verified, not assumed:
#   /hiwonderN/battery_status is std_msgs/UInt16 in MILLIVOLTS. Proven by the
#   vendor SDK's own table (hiwonder_driver_sdk.py::set_battery_level):
#       6V=0x1770(6000)  6.9V=0x1af4(6900)  8V=0x1f40(8000)  12V=0x2ee0(12000)
#   The in-code comment claiming the unit is "mAh" is a vendor error.
#   Live reading 7534 -> 7.534 V. The Mecanum low-voltage alarm default is
#   0x1af4 = 6.9 V, which makes this a 2S pack (8.4 V full).
#
# CARRIED OVER FROM THE WORKING LIMO API (do not simplify away):
#  [P2] Heartbeat on /rmf_fleet_heartbeat @2 Hz, consumed by the robot-side
#       rmf_watchdog.py, which cancels the active Nav2 goal if the heartbeat
#       stops mid-motion - "no blind driving on the last trajectory".
#  [P3] amcl_pose QoS is RELIABLE + TRANSIENT_LOCAL to match nav2_amcl, so the
#       latched last pose arrives even if the robot localized before we started.
#  [P6] Race-hardened command core: a per-robot monotonic _cmd_id tags every
#       navigate/stop so callbacks from superseded goals are ignored;
#       completion is set ONLY on STATUS_SUCCEEDED (CANCELED/ABORTED leave it
#       False so RMF replans); is_command_completed additionally gates on
#       distance-to-destination.
#       Tolerance stack for THIS fleet, do not reorder:
#           Nav2 xy 0.25  <  RMF merge 0.3  <  API gate 0.4
#       (Looser than the Limo fleet because hiwonder's Nav2 tolerance is 0.25.)

import math
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.executors import SingleThreadedExecutor
from tf2_ros import Buffer, TransformListener       # T1: live pose from TF

from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Header, UInt16              # B1: UInt16, not BatteryState
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus               # P6

# Completion distance gate. Must stay ABOVE Nav2's xy_goal_tolerance (0.25,
# verified in nav2_controller_dwb.yaml) and above the RMF merge radius (0.3).
# Below either value the fleet deadlocks.
GATE_M = 0.40

# R1 (2026-09-30): Nav2 ABORTs are often transient (BT recovery hiccup, someone in
# the way). Re-send the SAME goal this many times, this far apart, before leaving the
# leg to RMF - RMF's own replan after an abort took minutes on 2026-09-30, or never came.
MAX_ABORT_RETRIES = 3
LOST_GOAL_S = 15.0       # L1: running goal without feedback this long = lost with its server
ABORT_RETRY_DELAY_S = 1.0

DEFAULT_FULL_V = 8.4     # 2S fully charged
DEFAULT_EMPTY_V = 6.9    # vendor low-voltage alarm (0x1af4), Mecanum default


def euler_from_quaternion(x, y, z, w):
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    return math.atan2(t3, t4)


def quaternion_from_euler(ai, aj, ak):
    ai /= 2.0
    aj /= 2.0
    ak /= 2.0
    ci, si = math.cos(ai), math.sin(ai)
    cj, sj = math.cos(aj), math.sin(aj)
    ck, sk = math.cos(ak), math.sin(ak)
    cc, cs = ci * ck, ci * sk
    sc, ss = si * ck, si * sk
    return [cj * sc - sj * cs, cj * ss + sj * cc,
            cj * cs - sj * sc, cj * cc + sj * ss]


class RobotAPI(Node):
    def __init__(self, config_yaml, use_sim_time=False):
        super().__init__('hiwonder_client_api')
        if use_sim_time:
            self.set_parameters([rclpy.parameter.Parameter(
                'use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
        self._lock = threading.Lock()

        fleet_dict = config_yaml.get('rmf_fleet', {})
        self._fleet_name = fleet_dict.get('name', 'unknown_fleet')
        robots_dict = fleet_dict.get('robots', {})
        self.robot_names = list(robots_dict.keys())

        topics_cfg = config_yaml.get('robot_ros_topics', {})
        vmap = config_yaml.get('battery_voltage_map', {})
        self.full_v = float(vmap.get('full_v', DEFAULT_FULL_V))
        self.empty_v = float(vmap.get('empty_v', DEFAULT_EMPTY_V))

        self.positions = {}
        self.covariances = {}
        self.maps = {}
        self.batteries = {}
        self.voltages = {}
        self.nav_clients = {}
        self.initial_pose_pubs = {}
        self.command_completed = {}
        self.goal_handles = {}
        self._cmd_id = {}
        self._dest = {}
        self._last_goal = {}               # R1
        self._retries = {}                 # R1
        self._fb_t = {}                    # L1: last feedback time of the running goal
        self._needs_replan = {}              # G2

        for name in self.robot_names:
            self.positions[name] = None
            self.covariances[name] = 0.0
            self.batteries[name] = None      # unknown until the first BMS msg
            self.voltages[name] = None
            self.maps[name] = robots_dict.get(name, {}).get('initial_map', 'L1')
            self.command_completed[name] = True
            self._cmd_id[name] = 0
            self._dest[name] = None

        # P3: match nav2_amcl's publisher QoS or the latched pose is missed.
        amcl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        for name in self.robot_names:
            t = topics_cfg.get(name, {})
            pose_topic = t.get('amcl_pose', f'/{name}/amcl_pose')
            batt_topic = t.get('battery', f'/{name}/battery_status')
            nav_action = t.get('navigate_action', f'/{name}/navigate_to_pose')
            init_topic = t.get('initialpose', f'/{name}/initialpose')

            self.create_subscription(
                PoseWithCovarianceStamped, pose_topic,
                lambda msg, n=name: self._pose_callback(msg, n), amcl_qos)
            self.create_subscription(
                UInt16, batt_topic,
                lambda msg, n=name: self._battery_callback(msg, n), 10)
            self.nav_clients[name] = ActionClient(
                self, NavigateToPose, nav_action)
            self.initial_pose_pubs[name] = self.create_publisher(
                PoseWithCovarianceStamped, init_topic, 10)

            self.get_logger().info(
                f'[{name}] pose={pose_topic} battery={batt_topic} '
                f'action={nav_action}')

        # P2: heartbeat consumed by the robot-side rmf_watchdog.py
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
        p = msg.pose.pose
        q = p.orientation
        yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        with self._lock:
            self.positions[robot_name] = [p.position.x, p.position.y, yaw]
            self.covariances[robot_name] = msg.pose.covariance[0]

    # -------------------------------------------------------------- battery
    def _battery_callback(self, msg, robot_name):
        volts = msg.data / 1000.0            # UInt16 millivolts -> volts
        soc = (volts - self.empty_v) / (self.full_v - self.empty_v)
        soc = max(0.0, min(1.0, soc))
        with self._lock:
            self.voltages[robot_name] = volts
            self.batteries[robot_name] = soc

    def battery_soc(self, robot_name: str):
        with self._lock:
            return self.batteries.get(robot_name, None)

    def battery_voltage(self, robot_name: str):
        with self._lock:
            return self.voltages.get(robot_name, None)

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
        return math.hypot(pos[0] - dest[0], pos[1] - dest[1]) < GATE_M   # P6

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
        self._goal_result_cb(SimpleNamespace(result=lambda: SimpleNamespace(status=GoalStatus.STATUS_ABORTED)),
                   robot_name, cmd_id)

    def get_data(self, robot_name: str):
        map_str = self.map(robot_name)
        position = self.position(robot_name)
        battery_soc = self.battery_soc(robot_name)
        # None until BOTH a real pose AND a real battery reading exist - a
        # physical robot is never registered with fabricated state.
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
            self._dest[robot_name] = (pose[0], pose[1])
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
        for _ in range(4):                      # 2 s max; do not block longer,
            if client.server_is_ready():        # it stalls RMF's callback thread
                server_ready = True
                break
            time.sleep(0.5)
        if not server_ready:
            with self._lock:
                self.command_completed[robot_name] = True
            self.get_logger().error(
                f'[{robot_name}] navigate_to_pose server not ready - is the '
                f'namespaced Nav2 stack up on the robot?')
            return False

        fut = client.send_goal_async(
            goal_msg, feedback_callback=lambda _fb, n=robot_name: self._feedback(n))   # L1
        fut.add_done_callback(
            lambda f, n=robot_name, c=cmd_id: self._goal_response_cb(f, n, c))
        return True

    def _goal_response_cb(self, future, robot_name, cmd_id):
        with self._lock:
            if cmd_id != self._cmd_id.get(robot_name):        # P6: stale
                self.get_logger().info(
                    f'[{robot_name}] goal RESPONSE for stale cmd {cmd_id} '
                    f'(current is {self._cmd_id.get(robot_name)}) - discarded.')
                return
        goal_handle = future.result()
        if not goal_handle.accepted:                         # L2 (2026-10-14)
            # Rejected = the server is up but the robot is not ready (VDA 5050 bridge: robot offline or
            # just reconnecting). Nothing else would ever finish or replan this leg (seen live: robot parked
            # for minutes) - handle it like ABORTED: R1 re-sends it, then G2 asks RMF to replan.
            self.get_logger().error(
                f'[{robot_name}] goal REJECTED (cmd {cmd_id}) - handling as ABORTED (retry / replan)')
            from types import SimpleNamespace
            self._goal_result_cb(SimpleNamespace(result=lambda: SimpleNamespace(status=GoalStatus.STATUS_ABORTED)),
                       robot_name, cmd_id)
            return
        with self._lock:
            self.goal_handles[robot_name] = goal_handle
            self._fb_t[robot_name] = time.monotonic()   # L1: goal running
        rf = goal_handle.get_result_async()
        rf.add_done_callback(
            lambda f, n=robot_name, c=cmd_id: self._goal_result_cb(f, n, c))

    def _goal_result_cb(self, future, robot_name, cmd_id):
        with self._lock:
            if cmd_id != self._cmd_id.get(robot_name):        # P6: superseded
                self.get_logger().info(
                    f'[{robot_name}] goal RESULT for stale cmd {cmd_id} '
                    f'(current is {self._cmd_id.get(robot_name)}) - discarded '
                    f'(this is the exact path that silently ate a real '
                    f'SUCCEEDED on 2026-09-16 - now logged instead of silent).')
                return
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
                # Bug fix 2026-09-16: this handle already finished - clear it
                # so a later stop() (traffic negotiation calls this routinely)
                # has nothing stale to pop and cancel.
                self.goal_handles.pop(robot_name, None)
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
            # CANCELED (4) / ABORTED (6): stay False so RMF's own
            # too-far-from-path / delay watchdogs issue the replan.
            self.get_logger().warn(
                f'[{robot_name}] Nav2 goal ended status={status} '
                f'(cmd {cmd_id}) - not marking complete.')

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
            # Bug fix 2026-09-16: stop() used to unconditionally clear
            # command_completed, even when there was no goal in flight to
            # actually stop (goal_handles empty because it already finished).
            # Traffic negotiation calls stop() routinely and often lands
            # AFTER a goal has already succeeded - that used to silently wipe
            # the completion flag, permanently stranding the robot (RMF never
            # sees the leg finish, never issues the next one). Confirmed live
            # on hiwonder2 at waypoint #9 twice on 2026-09-16: Nav2 logged
            # "Goal succeeded" but the adapter never advanced.
            handle = self.goal_handles.pop(robot_name, None)
            self._fb_t.pop(robot_name, None)                   # L1
            self._cmd_id[robot_name] += 1     # still invalidate pending callbacks
            if handle is not None:
                self.command_completed[robot_name] = False
            else:
                self.get_logger().info(
                    f'[{robot_name}] stop() called with no active goal handle '
                    f'(already completed) - leaving command_completed as-is '
                    f'instead of erasing a real completion.')
        if handle is not None:
            handle.cancel_goal_async()
        return True


class RobotUpdateData:
    def __init__(self, robot_name: str, map: str, position: list,
                 battery_soc: float, requires_replan: bool = None):
        self.robot_name = robot_name
        self.position = position
        self.map = map
        self.battery_soc = battery_soc
        self.requires_replan = requires_replan
