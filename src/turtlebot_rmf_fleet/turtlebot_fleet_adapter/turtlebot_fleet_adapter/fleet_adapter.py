#!/usr/bin/env python3
# fleet_adapter.py - EasyFullControl adapter for the TurtleBot3 fleet (turtlebot1).
# Created 2026-10-03 from the Hiwonder fleet adapter (identical logic).
#
#  [F1] RobotState carries the REAL battery state-of-charge, decoded from the
#       turtlebot3_node's sensor_msgs/BatteryState (see RobotClientAPI header).
#  [F2] Delocalization guard: a physical AMCL covariance is never exactly 0.0,
#       so cov[0] > COV_GATE means the pose is not trustworthy and the state is
#       withheld from the traffic schedule.
#  [F3] A robot registers only once a real pose AND a real battery reading
#       exist - never with fabricated state.
#  [F4] stop() clears the execution ONLY if the activity identifier matches, so
#       a late stop for a superseded activity cannot kill the new leg.

import sys
import argparse
import yaml
import time
import threading
import rclpy
import rclpy.node
from rclpy.parameter import Parameter

import rmf_adapter
from rmf_adapter import Adapter
import rmf_adapter.easy_full_control as rmf_easy

from .RobotClientAPI import RobotAPI

# m^2 on cov[0]. Above this the pose is not trusted.
# NOTE: AMCL recovery (recovery_alpha_slow/fast) is ENABLED on these robots, so
# recovery injects random particles exactly when localization degrades, which
# spikes cov[0]. Withholding state then is correct - but it does mean RMF
# briefly loses sight of a robot that is still physically moving. Watch for it.
COV_GATE = 0.5

# Seconds to wait for a robot's FIRST real pose + battery reading before giving
# up on it. Without this the pre-registration loop below spins forever on an
# offline robot - and because it runs BEFORE adapter.start(), ONE absent robot
# prevents EVERY other robot from registering. A powered-off robot must degrade
# the fleet, not take it down.
REGISTRATION_TIMEOUT_S = 60.0


class RobotAdapter:
    def __init__(self, name, api, node):
        self.name = name
        self.api = api
        self.node = node
        self.execution = None
        self.update_handle = None

    def navigate(self, destination, execution):
        self.node.get_logger().info(
            f"[{self.name}] Clearance granted -> {destination.position}")
        self.execution = execution
        self.api.navigate(self.name, destination.position,
                          destination.map, destination.speed_limit)

    def stop(self, activity):
        # F4 - only stop if this refers to the CURRENT activity.
        if self.execution is not None \
                and self.execution.identifier.is_same(activity):
            self.node.get_logger().info(
                f"[{self.name}] Traffic override. Stopping.")
            self.api.stop(self.name)
            self.execution = None

    def execute_action(self, category, description, execution):
        self.node.get_logger().info(f"[{self.name}] Action {category}.")
        self.execution = execution
        self.execution.finished()

    def update(self):
        data = self.api.get_data(self.name)
        if data is None:
            return

        # G2: Nav2 kept failing this leg (obstacle, false success) - get a fresh plan
        # from RMF instead of leaving the robot parked until someone intervenes.
        self.api.check_goal_alive(self.name)                 # L1: goal lost with its server -> ABORTED
        if self.update_handle is not None and self.api.consume_replan(self.name):
            self.node.get_logger().warn(f"[{self.name}] requesting RMF replan")
            self.update_handle.more().replan()

        cov = self.api.pose_covariance(self.name)
        if cov > COV_GATE:                                   # F2
            self.node.get_logger().warn(
                f"[{self.name}] AMCL cov {cov:.2f} > {COV_GATE} - pose not "
                f"trusted; state withheld. Re-localize the robot.",
                throttle_duration_sec=5.0)
            return

        if self.execution is not None \
                and self.api.is_command_completed(self.name):
            self.node.get_logger().info(f"[{self.name}] Leg finished.")
            self.execution.finished()
            self.execution = None

        state = rmf_easy.RobotState(
            data.map, data.position, data.battery_soc)       # F1
        if self.update_handle is not None:
            current_activity = (
                self.execution.identifier
                if self.execution is not None else None)
            self.update_handle.update(state, current_activity)


def main(argv=sys.argv):
    rclpy.init(args=argv)
    rmf_adapter.init_rclcpp()

    parser = argparse.ArgumentParser()
    parser.add_argument("-c", "--config_file", type=str, required=True)
    parser.add_argument("-n", "--nav_graph", type=str, required=True)
    parser.add_argument("-sim", "--use_sim_time", action="store_true")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv)[1:])

    with open(args.config_file, "r") as f:
        config_yaml = yaml.safe_load(f)

    fleet_name = config_yaml['rmf_fleet']['name']
    node = rclpy.node.Node(f'{fleet_name}_easy_adapter')
    adapter = Adapter.make(f'{fleet_name}_easy_adapter')

    if args.use_sim_time:
        node.set_parameters(
            [Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        adapter.node.use_sim_time()

    api = RobotAPI(config_yaml=config_yaml, use_sim_time=args.use_sim_time)

    fleet_config = rmf_easy.FleetConfiguration.from_config_files(
        args.config_file, args.nav_graph)

    # The merge values MUST match the YAML keys exactly. Whether this rmf build
    # exposes them as python bindings is version-dependent (verified absent as a
    # plain attribute in 2.12), so probe every known binding name and LOG the
    # outcome - the running config must never be a guess.
    for attr, val in (('max_merge_waypoint_distance', 0.30),
                      ('max_merge_lane_distance', 0.5)):
        applied = False
        for candidate in (attr, 'set_' + attr):
            try:
                obj = getattr(fleet_config, candidate)
                if callable(obj):
                    obj(val)
                else:
                    setattr(fleet_config, attr, val)
                applied = True
                break
            except AttributeError:
                continue
        node.get_logger().info(
            f"merge setting {attr}={val}: "
            f"{'APPLIED via python' if applied else 'NOT in bindings - relying on the YAML key + Nav2 xy tol 0.25 < 0.3'}")

    fleet_handle = adapter.add_easy_fleet(fleet_config)

    robot_adapters = {}
    for robot_name in config_yaml['rmf_fleet']['robots']:
        robot_config = fleet_config.get_known_robot_configuration(robot_name)
        rob = RobotAdapter(robot_name, api, node)
        callbacks = rmf_easy.RobotCallbacks(
            rob.navigate, rob.stop, rob.execute_action)

        data = api.get_data(robot_name)                      # F3
        deadline = time.time() + REGISTRATION_TIMEOUT_S
        while data is None and time.time() < deadline:
            v = api.battery_voltage(robot_name)
            p = api.position(robot_name)
            node.get_logger().info(
                f"Waiting for {robot_name}: "
                f"pose={'OK' if p else 'MISSING (robot localized?)'} "
                f"battery={'%.2f V' % v if v is not None else 'MISSING (bringup up?)'}"
                f"  [{deadline - time.time():.0f}s left]")
            time.sleep(1.0)
            data = api.get_data(robot_name)

        if data is None:
            node.get_logger().error(
                f"{robot_name} did not report a pose AND a battery reading "
                f"within {REGISTRATION_TIMEOUT_S:.0f}s - SKIPPING it. The rest "
                f"of the fleet will still come up. Check that the robot is "
                f"powered, its stack is running and it is localized.")
            continue

        initial_state = rmf_easy.RobotState(
            data.map, data.position, data.battery_soc)
        update_handle = fleet_handle.add_robot(
            robot_name, initial_state, robot_config, callbacks)
        rob.update_handle = update_handle
        robot_adapters[robot_name] = rob
        node.get_logger().info(
            f"{robot_name} registered at {data.position} "
            f"SoC {data.battery_soc*100:.0f}%")

    if not robot_adapters:
        node.get_logger().error(
            "No robots registered - refusing to start the adapter. "
            "Bring at least one robot up, then restart.")
        rclpy.shutdown()
        return

    node.get_logger().info(
        f"Registered {len(robot_adapters)}/{len(config_yaml['rmf_fleet']['robots'])} "
        f"robots: {list(robot_adapters)}")
    adapter.start()

    def update_loop():
        freq = config_yaml['rmf_fleet'].get(
            'robot_state_update_frequency', 10.0)
        st = 1.0 / freq
        while rclpy.ok():
            for rob in robot_adapters.values():
                try:
                    rob.update()
                except Exception as e:
                    node.get_logger().error(f"Update {rob.name}: {e}")
            time.sleep(st)

    threading.Thread(target=update_loop, daemon=True).start()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
