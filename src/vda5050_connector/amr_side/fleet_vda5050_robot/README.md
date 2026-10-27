# fleet_vda5050_robot — robot side of the VDA 5050 link (the AGV role)

Runs **on each robot**, next to the robot's own stack (Nav2, AMCL, drivers, `rmf_watchdog.py`, limo2 `jack_server.py`).
It reads the robot's existing topics and calls its existing Nav2 action / jack services — **nothing in the robot's
ROS / Nav2 configuration is changed** — and talks to the laptop only through MQTT (VDA 5050 v2.0.0 JSON, broker on the
laptop `192.168.0.140:1883`). ROS on the robot = **CycloneDDS on 127.0.0.1 only** (`dds/cyclonedds_localhost.xml`).

```
 robot ROS (127.0.0.1)                                 MQTT  uagv/v2/<mfr>/<sn>/...      laptop
 TF map->base, /<r>/amcl_pose, /<r>/odom, battery  ──► visualization (5 Hz), state (1 Hz + events) ──► listener
 /limo2/jack_state, Nav2 results, jack responses   ──► state (lastNodeId, nodeStates, actionStates, loads, errors)
 /<r>/navigate_to_pose goal / cancel               ◄── order / instantActions cancelOrder         ◄── talker
 /limo2/jack_up | jack_down                        ◄── order node action pick | drop
 /<r>/initialpose                                  ◄── instantActions initPosition
 /rmf_fleet_heartbeat (republished locally)        ◄── fms/v1/heartbeat/<fleet>  (keeps rmf_watchdog.py working)
 connection ONLINE (retained) / Last Will CONNECTIONBROKEN / OFFLINE on clean stop
```

## Files
| File | Role |
|---|---|
| `fleet_vda5050_robot/agv.py` | VDA 5050 AGV logic, **no ROS**: accept/reject orders, drive node to node, pick/drop, cancelOrder, initPosition, stateRequest; builds `state` / `visualization` / `connection` |
| `fleet_vda5050_robot/robot_node.py` | ROS node `vda5050_robot`: robot topics/action/services ⇄ `agv.py`; MQTT client; heartbeat relay |
| `fleet_vda5050_robot/config.py`, `config/<robot>.yaml` | one config per robot: identity, fleet, base frame, battery topic/type/range, jack, ROS names, MQTT, rates |
| `fleet_vda5050_robot/vda5050/protocol.py`, `mqtt_link.py` | **exact copies** of the laptop package files (`test_agv.py` fails if they drift) |
| `fleet_vda5050_robot/tools/fake_stack.py` | fake robot ROS stack for laptop tests only (Nav2 action, TF, AMCL, odom, battery, jack with jack_server's rules) |
| `launch/robot.launch.py` | `ros2 launch fleet_vda5050_robot robot.launch.py robot:=limo1` |
| `test/test_agv.py` | 15 unit tests; every produced message validated against the official 2.0.0 schemas |

## Behaviour (VDA 5050 v2.0.0, cross-checked with InOrbit, EIU tb3, ROS-Industrial vda5050_core, Intel bridges)
* **order**: accepted only when idle (else WARNING `orderUpdateError` referencing the orderId); same orderId+updateId
  ignored; order updates (stitching) rejected; wrong mapId → `validationError`; first node = current pose; each released
  node → Nav2 goal (theta from the node; **heading kept when `allowedDeviationTheta` ≥ 3 rad**, e.g. hiwonder2 heading-lock);
  Nav2 SUCCEEDED → node reached; Nav2 failure → FATAL `noRouteError` (order kept until cancelOrder).
* **pick / drop** (limo2): HARD node action → `/limo2/jack_up` / `jack_down`; `actionStates` RUNNING → FINISHED/FAILED with
  jack_server's message; `loads` + `information[jackState]` from `/limo2/jack_state`. jack_server's safety rules stay in force.
* **cancelOrder**: cancels Nav2, clears node/edge states; FINISHED only once Nav2 has really ended the goal (≤ 5 s) —
  Nav2's bt_navigator aborts a goal that arrives while it handles a cancel (`terminate_all`), so no new order is
  accepted before that; a running jack move is never cut half way; nothing to cancel → FAILED + WARNING `noOrderToCancel`.
* **Nav2 goal cancelled by someone else** (e.g. `rmf_watchdog.py` halting the robot when the FMS heartbeat is lost)
  → FATAL `noRouteError`, so the laptop sees the leg failed instead of waiting forever.
* **initPosition** → `/<r>/initialpose` (σ 0.5 m / 15°); **stateRequest** → state now; others → FAILED "not supported";
  `factsheetRequest` → not configured (needs real robot dimensions/limits).
* **state**: `agvPosition` from TF map→base (positionInitialized = TF ≤ 1 s old), `localizationScore = 1 − amcl cov[0]`,
  `velocity` from odom, `driving` from odom twist, battery % from the robot's voltage range, info `amclCovariance`.
* Robot node stopped cleanly → `OFFLINE` and any running Nav2 goal cancelled (never driving unsupervised).

## Deploy / run (from the laptop)
```bash
cd ~/ros2_fleet/src/vda5050_connector/launcher
./Fleet_VDA.sh deploy --robots limo1,hiwonder1        # copy + build into <container>:/root/vda5050_ws
./Fleet_VDA.sh start  --robots limo1,hiwonder1        # bringup -> Nav2 -> watchdog -> this node (CycloneDDS localhost)
./Fleet_VDA.sh status | logs | stop
```
Needs on the robot: `python3-paho-mqtt` (apt, 1.5.1) and `ros-humble-rmw-cyclonedds-cpp`. Installed 2026-10-14 on
limo1, hiwonder1, hiwonder2, turtlebot1 (inside their existing containers) and limo2 (bare metal, Ubuntu 22.04 /
JetPack 6, `/home/agilex/vda5050_ws`; deployed + built, not started yet).
`./Fleet_VDA.sh restart-vda` restarts only this node after a deploy (Nav2 / AMCL keep running).

## Verified
See `../../README.md` → "Live robot verification" (2026-10-14).
