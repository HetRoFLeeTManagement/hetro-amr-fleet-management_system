#!/usr/bin/env python3
# fleet_adapter.py — limo2_fleet adapter (copied from limo_rmf_fleet 2026-10-06).
# Same as the shared limo adapter, plus:
#  [D1] delivery bids filtered by payload_capability (sku / items / kg, and - J2 - the
#       jack must be DOWN, read from /<robot>/jack_state).
#  [D2] (2026-10-07) payload_handler: answers RMF's /dispenser_requests (pickup -> jack UP)
#       and /ingestor_requests (dropoff -> jack DOWN) by calling jack_server.py on the robot.
#
# Original header:
# fleet_adapter.py — EasyFullControl adapter for the physical Limo Pro fleet.
# Baseline: the working Isaac-Sim EFC adapter. Physical changes:
#  [F1] RobotState carries the REAL BMS state-of-charge (data.battery_soc).
#  [F2] Delocalization guard: physical AMCL cov is never exactly 0.0; if
#       cov[0] > COV_GATE the state is withheld from the traffic schedule.
#  [F3] Robots register only once a real pose AND real BMS reading exist.
#  [F4] stop() clears the execution ONLY if the activity identifier matches
#       (late stop for a superseded activity must not kill the new leg).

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
from .payload_capability import PayloadCapability          # D1
from .payload_handler import PayloadHandler                # D2

COV_GATE = 0.5

# Seconds to wait for a robot's FIRST real pose + battery reading before giving
# up on it. Without this the pre-registration loop below spins forever on an
# offline robot - and because it runs BEFORE adapter.start(), ONE absent robot
# prevents EVERY other robot from registering. A powered-off robot must degrade
# the fleet, not take it down.
REGISTRATION_TIMEOUT_S = 60.0   # m^2 on cov[0]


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
        # F4 — only stop if this stop refers to the CURRENT activity.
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
                f"[{self.name}] AMCL cov {cov:.2f} > {COV_GATE} — pose not "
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

    # Merge radii: the YAML keys may or may not be parsed by this rmf build
    # (verified absent as a Python attribute in 2.12). Probe every known
    # binding name; log the outcome so the running config is never a guess.
    # 0.25 must match the YAML key exactly, or the effective merge radius
    # depends on whether this rmf build exposes the python binding.
    for attr, val in (('max_merge_waypoint_distance', 0.25),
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
            f"{'APPLIED via python' if applied else 'NOT in bindings — relying on YAML key + Nav2 xy tol 0.15 < 0.25'}")

    fleet_handle = adapter.add_easy_fleet(fleet_config)

    # D1: only bid for deliveries this fleet's mechanism can carry. Replaces the
    # accept-everything filter that task_capabilities.delivery: true installs.
    if config_yaml['rmf_fleet'].get('task_capabilities', {}).get('delivery', False):
        capability = PayloadCapability(config_yaml, fleet_name,
                                       jack_state_fn=api.jack_state,      # J2
                                       jack_robots=api.jack_robots)
        fleet_handle.more().consider_delivery_requests(
            capability.make_callback('pickup', node.get_logger()),
            capability.make_callback('dropoff', node.get_logger()))
        node.get_logger().info(f"Delivery capability: {capability.summary()}")

    robot_adapters = {}
    for robot_name in config_yaml['rmf_fleet']['robots']:
        robot_config = fleet_config.get_known_robot_configuration(robot_name)
        rob = RobotAdapter(robot_name, api, node)
        callbacks = rmf_easy.RobotCallbacks(
            rob.navigate, rob.stop, rob.execute_action)

        data = api.get_data(robot_name)                      # F3
        deadline = time.time() + REGISTRATION_TIMEOUT_S
        while data is None and time.time() < deadline:
            node.get_logger().info(
                f"Waiting for initial pose AND BMS of {robot_name}... "
                f"(robot bringup up? robot localized?)"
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

    if not robot_adapters:
        node.get_logger().error(
            "No robots registered - refusing to start the adapter. "
            "Bring at least one robot up, then restart.")
        rclpy.shutdown()
        return

    node.get_logger().info(
        f"Registered {len(robot_adapters)}/{len(config_yaml['rmf_fleet']['robots'])} "
        f"robots: {list(robot_adapters)}")

    # D2: needs the registered robots' update handles (task id -> robot).
    if config_yaml.get('payload_handler'):
        PayloadHandler(api, fleet_name, config_yaml,
                       {n: r.update_handle for n, r in robot_adapters.items()},
                       node.get_logger())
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
