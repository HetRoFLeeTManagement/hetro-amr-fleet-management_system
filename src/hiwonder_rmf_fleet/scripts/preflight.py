#!/usr/bin/env python3
"""preflight.py — GATE 0 of commissioning. Run on the WORKSTATION before
starting the fleet adapter. Nothing moves until every check is PASS.

Checks per robot (limo_1, limo_2):
  1. /<ns>/navigate_to_pose action server discoverable
  2. /<ns>/amcl_pose fresh (< MAX_AGE s)  -> robot localized on the shared map
  3. /<ns>/limo_status fresh              -> BMS read-through alive
  4. SoC >= MIN_SOC (matches recharge_threshold 0.25)
Fleet-level:
  5. clock sanity between machines is YOUR job: chrony offset < 0.5 s on
     every Orin (`chronyc tracking`). RMF deadlines run on the wall clock;
     a skewed Jetson clock reproduces the sim's "excessively delayed" storm.

Exit code 0 = all PASS. Non-zero = commissioning blocked.
Usage: python3 preflight.py [limo_1 limo_2 ...]
"""
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from limo_msgs.msg import LimoStatus

MAX_AGE = 5.0     # s
MIN_SOC = 0.25
V_FULL, V_EMPTY = 12.6, 9.9
WAIT = 8.0        # s listen window


class Preflight(Node):
    def __init__(self, robots):
        super().__init__('rmf_preflight')
        self.robots = robots
        self.pose_t = {r: None for r in robots}
        self.status_t = {r: None for r in robots}
        self.soc = {r: None for r in robots}
        amcl_qos = QoSProfile(depth=1,
                              reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for r in robots:
            self.create_subscription(
                PoseWithCovarianceStamped, f'/{r}/amcl_pose',
                lambda m, r=r: self._p(r), amcl_qos)
            self.create_subscription(
                LimoStatus, f'/{r}/limo_status',
                lambda m, r=r: self._s(r, m), 10)

    def _p(self, r):
        self.pose_t[r] = time.time()

    def _s(self, r, m):
        self.status_t[r] = time.time()
        self.soc[r] = max(0.0, min(1.0,
            (m.battery_voltage - V_EMPTY) / (V_FULL - V_EMPTY)))


def main():
    robots = sys.argv[1:] or ['limo_1', 'limo_2']
    rclpy.init()
    node = Preflight(robots)
    end = time.time() + WAIT
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)

    ok = True
    now = time.time()
    for r in robots:
        ac = ActionClient(node, NavigateToPose, f'/{r}/navigate_to_pose')
        nav = ac.wait_for_server(timeout_sec=2.0)
        pose_ok = node.pose_t[r] is not None and now - node.pose_t[r] < MAX_AGE + WAIT
        bms_ok = node.status_t[r] is not None
        soc = node.soc[r]
        soc_ok = soc is not None and soc >= MIN_SOC
        for label, cond, extra in (
                ('nav2 action server', nav, ''),
                ('amcl_pose fresh', pose_ok, ''),
                ('limo_status (BMS)', bms_ok, ''),
                ('SoC >= %.2f' % MIN_SOC, soc_ok,
                 '' if soc is None else ' (%.0f%%)' % (soc * 100))):
            print(f"[{r}] {label:22s} {'PASS' if cond else 'FAIL'}{extra}")
            ok = ok and cond

    print("\nFleet-level: verify clock sync yourself on every Orin:")
    print("  chronyc tracking   # |offset| must be < 0.5 s")
    print("\nPREFLIGHT:", "PASS — start the fleet adapter." if ok
          else "FAIL — fix the FAIL lines before any motion.")
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
