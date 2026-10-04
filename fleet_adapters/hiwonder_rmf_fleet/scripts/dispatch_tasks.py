#!/usr/bin/env python3
"""WMS-style task dispatcher for the Limo fleet.
LESSONS BAKED IN:
  * 8 s stagger between dispatches (simultaneous dispatch of 3+ tasks
    provoked the negotiation depth-2 forfeit storm in sim).
  * Place names are read from the LIVE graph names you pass in — a wrong
    name is rejected by the dispatcher ('cannot be found in the navigation
    graph'), so verify with: python3 scripts/validate_graph.py nav_graph/0.yaml
Usage:
  python3 dispatch_tasks.py wp_a wp_b        # one patrol task A->B
  python3 dispatch_tasks.py --demo           # two staggered patrols
"""
import sys, json, time, uuid
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rmf_task_msgs.msg import ApiRequest

# Real robots run on the wall clock (no RTF): stagger = time for the leading
# robot to clear the shared exit segment. 20 s covers ~5 m at 0.25 m/s.
# Override: --stagger 30
STAGGER_S = 20.0


def make_patrol(places, rounds=1):
    return {"type": "dispatch_task_request",
            "request": {"category": "patrol",
                        "description": {"places": places, "rounds": rounds},
                        "requester": "limo_wms"}}


def main():
    rclpy.init()
    node = rclpy.create_node('limo_wms')
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(ApiRequest, '/task_api_requests', qos)
    time.sleep(1.0)

    global STAGGER_S
    if '--stagger' in sys.argv:
        i = sys.argv.index('--stagger')
        STAGGER_S = float(sys.argv[i + 1])
        del sys.argv[i:i + 2]

    if '--demo' in sys.argv:
        tasks = [["patrol_a", "patrol_b"], ["patrol_b", "patrol_a"]]
    else:
        if len(sys.argv) < 3:
            print(__doc__); return
        tasks = [sys.argv[1:3]]

    for places in tasks:
        msg = ApiRequest()
        msg.request_id = "wms_" + str(uuid.uuid4())[:8]
        msg.json_msg = json.dumps(make_patrol(places))
        pub.publish(msg)
        node.get_logger().info(f"Dispatched: {' -> '.join(places)}")
        if places is not tasks[-1]:
            time.sleep(STAGGER_S)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
