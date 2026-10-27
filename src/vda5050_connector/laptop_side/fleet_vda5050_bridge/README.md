# fleet_vda5050_bridge — laptop side of the RMF ⇄ VDA 5050 (MQTT) link

**Status (2026-10-12): laptop side COMPLETE — talker (laptop → robots) and listener (robots → laptop),
tested with fake robots AND with the real Open-RMF (schedule, dispatcher, the 4 unmodified fleet adapters) on
localhost.** Next: the robot side (tomorrow). Nothing here touches the robots, the existing fleet adapters or the
dashboard.

```
 LAPTOP — local ROS only (CycloneDDS on 127.0.0.1, domain 0)                     MQTT (Mosquitto :1883)
 ┌────────────────────────────────┐   same ROS names as today   ┌──────────────────────────────┐
 │ RMF fleet adapters             │ ──navigate_to_pose goal───► │ vda5050_talker               │ ──order──────────► uagv/v2/<mfr>/<sn>/order
 │ (RobotClientAPI.py)            │ ──goal cancel─────────────► │  • one-leg orders            │ ──cancelOrder────► uagv/v2/<mfr>/<sn>/instantActions
 │ limo2 payload_handler.py       │ ──/limo2/jack_up|down─────► │  • pick / drop orders        │ ──pick/drop──────► uagv/v2/AgileX/limo2/order
 │ dashboard (fleet_bridge.py)    │ ──initialpose, goal_pose──► │  • initPosition              │ ──initPosition───► .../instantActions
 │ every adapter                  │ ──/rmf_fleet_heartbeat────► │  • heartbeat forwarding      │ ──heartbeat──────► fms/v1/heartbeat/<fleet>
 │                                │ ◄─result / response──────── │  • follows robot `state`     │ ◄─state, visualization, connection── uagv/v2/<mfr>/<sn>/...
 └────────────────────────────────┘                             └──────────────────────────────┘
```

```
 ROBOTS (later: robot side)                MQTT                         LAPTOP — vda5050_listener
 uagv/v2/<mfr>/<sn>/visualization  ── agvPosition, velocity ──────────► /tf map→<base_frame>, /<r>/odom, /<r>/amcl_pose
 uagv/v2/<mfr>/<sn>/state          ── battery, localization, loads ───► /<r>/amcl_pose, battery topic, /limo2/jack_state
 uagv/v2/<mfr>/<sn>/connection     ── ONLINE / CONNECTIONBROKEN ──────► online/offline, /vda5050/robot_states (JSON)
                                                                         └─► read by the RMF fleet adapters + dashboard
```

The talker serves on the laptop **exactly the interfaces the robots serve today** (`/<robot>/navigate_to_pose`,
`/limo2/jack_up`, …), so the RMF fleet adapters and the dashboard need no change ("transparent mirror"). During the
pilot, `ros.prefix: "/vda"` moves everything to `/vda/<robot>/…` so it cannot clash with a robot still on Zenoh.

---

## 1. What is sent — exact mapping (laptop → robot)

Robot identities (from `config/bridge.yaml`): `AgileX/limo1`, `AgileX/limo2`, `Hiwonder/hiwonder1`,
`Hiwonder/hiwonder2`, `ROBOTIS/turtlebot1`. VDA 5050 version **2.0.0**, `mapId` **L1**.

| ROS input on the laptop (who sends it today) | VDA 5050 message (MQTT topic) | Content |
|---|---|---|
| goal on `/<r>/navigate_to_pose` (`RobotClientAPI.navigate()`, one RMF leg) | **order** (`uagv/v2/<mfr>/<sn>/order`, QoS 0) | node 0 = robot's current pose (from its last `visualization`/`state`), edge 1 (`maxSpeed` = fleet `limits.linear`), node 2 = goal x, y, θ with `allowedDeviationXY` = Nav2 goal tolerance (hiwonder2 also `allowedDeviationTheta 3.1`). All released, no horizon. |
| cancel of that goal (`RobotClientAPI.stop()`, dashboard cancel / E-STOP) | **instantActions** `cancelOrder` (HARD) | robot stops and deletes the order |
| new goal while an order still runs (RMF replan) | `cancelOrder`, wait until the robot is idle, then the new **order** | VDA 5050 does not allow replacing a running order with a new `orderId` |
| `/limo2/jack_up` (`payload_handler.py`, RMF load) | **order** with ONE node (current pose) + action **`pick`** (HARD, `loadType=pallet`, `lhd=jack`) | pick/drop are node actions only — not allowed as instant actions (spec 6.8.1) |
| `/limo2/jack_down` (RMF unload) | same with **`drop`** | |
| `/<r>/initialpose` (dashboard "set pose") | **instantActions** `initPosition` (x, y, theta, mapId, lastNodeId) | |
| `/<r>/goal_pose` (dashboard manual goal) | one-leg **order** (like a Nav2 goal) | |
| `/rmf_fleet_heartbeat` (every adapter, 2 Hz, `frame_id` = fleet) | `fms/v1/heartbeat/<fleet>` `{"fleet","seq","timestamp"}` | **extension** (VDA 5050 has no master heartbeat); the robot side will re-publish it locally so `rmf_watchdog.py` keeps halting a robot 3 s after the laptop/link dies |
| (talker start / stop) | `fms/v1/master/connection` retained `ONLINE` / `OFFLINE`, Last Will `CONNECTIONBROKEN` | lets the robots know the master is gone |
| (talker start) | **instantActions** `stateRequest` to every robot | get each pose at once (robots report only on events / every 30 s otherwise) |

### How the result goes back to RMF (from the robot's `state`)
| Robot reports | Talker answers |
|---|---|
| `orderId` = ours, no node/edge states left, `lastNodeId` = our goal node | navigate_to_pose **SUCCEEDED** |
| FATAL error while our order runs (e.g. `noRouteError`) | **ABORTED** (+ `cancelOrder` to clear the robot's blocked order) |
| order rejected (WARNING `orderUpdateError` / `validationError` / `noRouteError` naming our order) | **ABORTED** |
| our `orderId` not seen within `order_accept_s` (5 s) | **ABORTED** (+ `cancelOrder`) |
| `cancelOrder` FINISHED (or `noOrderToCancel`) | **CANCELED** |
| a newer goal for the same robot | old goal **ABORTED** (preempted — RobotClientAPI ignores stale results by its cmd_id) |
| robot `connection` OFFLINE / CONNECTIONBROKEN, or no state/visualization for `link_stale_s` (3 s) | new goals **REJECTED** immediately; running goal **ABORTED** |
| `actionStates[pick/drop]` FINISHED / FAILED (+ `resultDescription`) | jack service `success` true / false, `message` = resultDescription |
| robot busy (an order runs) when a jack call comes | jack service `success=false`, "busy" — never interrupts a drive |

Command results only need the robot's `state`, `visualization` and `connection`; re-publishing robot telemetry as ROS
topics (pose → TF / amcl_pose, battery, jack_state …) is the **listener** (next step, see
`../../TOPICS_AND_DATA_MAPPING.md` §2).

## 1b. What is received — exact mapping (robot → laptop, the listener)

Every message must first pass the **acceptance rules** (else it is dropped and counted, never half-used):
1. JSON object, valid against the official VDA 5050 **2.0.0** JSON schema of its subtopic (`listener.strict_schema`);
2. header `manufacturer` / `serialNumber` = the ones in the MQTT topic (spec 6.3/6.4) — no impostors;
3. header `version` major = 2;
4. `headerId` not a duplicate / not out of order (spec 6.4). A restarted robot (headerId back to 0, or
   `connection: ONLINE`) is accepted again; missing ids are counted as lost messages (QoS 0).

| VDA 5050 field (robot sends) | ROS on the laptop (exact name, type, QoS) | Read today by |
|---|---|---|
| `visualization` + `state` → `agvPosition {x, y, theta, mapId}` | `/tf` **map → `limo1_base_link` / `limo2_base_footprint` / `hiwonder1_base_footprint` / `hiwonder2_base_footprint` / `turtlebot1_base_footprint`** (only while `positionInitialized`) | RMF pose (rejects TF older than 1 s), dashboard map |
| `agvPosition.localizationScore` (0..1) | `/<r>/amcl_pose` PoseWithCovarianceStamped, RELIABLE + TRANSIENT_LOCAL, **cov[0] = 1 − score** (not localized → 1.0; score missing → 0.05) | RMF `COV_GATE` 0.5 (⇔ score < 0.5 withholds the robot), dashboard |
| `state.batteryState.batteryVoltage` (optional) or `batteryCharge` % (required) → volts with the robot's range | `/limo1/status`, **`/limo2_status`** (limo_msgs/LimoStatus.battery_voltage), `/hiwonder1/battery_status`, `/hiwonder2/battery_status` (std_msgs/UInt16 **mV**), `/turtlebot1/battery_state` (sensor_msgs/BatteryState voltage + percentage) | RMF SoC (computed by the adapter, same result as the robot's %), dashboard |
| `visualization.velocity {vx, vy, omega}` | `/<r>/odom` nav_msgs/Odometry (twist only) | dashboard speed + "online" |
| `state.information[jackState]` (exact) else `loads` (`[]` → `0`, load → `1`); robot offline → `OFFLINE` | `/limo2/jack_state` std_msgs/String, RELIABLE + TRANSIENT_LOCAL, 1 Hz + on change | limo2 `payload_capability` (bids for pallets only when `0`) |
| `connection` + everything above | `/vda5050/robot_states` std_msgs/String JSON, 1 Hz: online, connection, last heard, clock skew, accepted / rejected / duplicate / lost counts, orderId, errors, actions, loads | dashboard / debugging (new) |

A robot is **offline** when it reported `OFFLINE`/`CONNECTIONBROKEN` with no data after that notice, or sent
nothing for `link_stale_s` (3 s): its TF stops (the RMF adapter then stops trusting the pose) and jack → `OFFLINE`.
A death notice that is *older* than the robot's latest data (stale retained message, or a Last Will caused by a
second client with the same MQTT id) does not make it offline. Stamps: `listener.stamp: receive` (laptop clock,
immune to robot clock skew; skew is still measured and shown in robot_states) or `robot`.

---

## 2. Files

```
fleet_vda5050_bridge/
├── config/bridge.yaml            robots (VDA identity, fleet, max speed, Nav2 tolerances, jack), MQTT, timeouts, ROS prefix
├── launch/bridge.launch.py       talker + listener together:  ros2 launch fleet_vda5050_bridge bridge.launch.py
├── launch/talker.launch.py, listener.launch.py   each alone ([config:=…] [ros_prefix:=/vda])
├── fleet_vda5050_bridge/
│   ├── vda5050/                  pure Python (no ROS) — reusable by the robot side
│   │   ├── protocol.py             version, topic names, QoS per subtopic, header (headerId per topic), timestamps
│   │   ├── messages.py             builders: navigation order, pick/drop order, cancelOrder, initPosition, stateRequest, heartbeat
│   │   ├── state_eval.py           robot `state` → PENDING / RUNNING / SUCCEEDED / FAILED for orders, actions, cancel
│   │   ├── decode.py               listener: acceptance rules + conversions (pose, cov, battery V, jack, velocity)
│   │   └── schema.py               validation against the official JSON schemas in ../../spec/VDA5050 (2.0.0)
│   ├── config.py                 bridge.yaml → dataclasses
│   ├── mqtt_link.py              one paho connection: auto-reconnect, re-subscribe, Last Will, birth messages
│   ├── robot_link.py             what the robot last reported (connection / state / visualization), online check, pose
│   ├── talker.py                 per-robot command logic (no ROS): send, follow, cancel, preempt, pick/drop
│   ├── talker_node.py            the ROS node: action servers, jack services, topic subscriptions → talker.py
│   ├── listener_node.py          the ROS node: MQTT state/visualization/connection → TF, amcl_pose, battery, odom, jack_state
│   └── tools/
│       ├── mock_agv.py             fake robots on MQTT (behave like the InOrbit robot connector) + failure hooks,
│       │                           --charge-only, --score, --inject-bad (invalid / impostor / wrong-version / non-JSON)
│       ├── mock_rmf.py             fake RMF / dashboard on ROS (same messages as RobotClientAPI / payload_handler / fleet_bridge)
│       ├── mqtt_monitor.py         watch MQTT, schema-check every VDA 5050 message, optional JSON-lines recording
│       ├── procs.py                process handling for the e2e runners (always cleans up, also on Ctrl+C)
│       ├── e2e_talker.py           talker: fake RMF → talker → MQTT → fake robots; checks results + traffic
│       ├── e2e_listener.py         listener: fake robots → listener → judged by the REAL adapters' RobotAPI
│       └── e2e_rmf.py              REAL Open-RMF (schedule, dispatcher, 4 fleet adapters) + bridge + fake robots
└── test/
    ├── test_messages.py          builders valid against the official schemas (incl. a negative test)
    ├── test_state_eval.py        outcome decisions from state messages (InOrbit + spec variants)
    ├── test_talker.py            command logic with a fake MQTT link (offline, preempt, cancel, busy, timeouts, pick/drop)
    ├── test_decode.py            listener acceptance rules + conversions; fake robots' own messages are valid
    ├── config/bridge_test.yaml   bridge.yaml + robot "ghost1" that is never online
    └── integration/test_link_loss.sh   private broker killed / restarted, robot killed (Last Will)
```

---

## 3. Build

Built **inside `vda5050_connector/`** (own `build/ install/ log/`), so the fleet's `~/ros2_fleet/install` is untouched;
the `COLCON_IGNORE` in `vda5050_connector/` keeps the normal `colcon build` of `~/ros2_fleet` from seeing it.
```bash
cd ~/ros2_fleet/src/vda5050_connector
source /opt/ros/humble/setup.bash
colcon build --base-paths laptop_side/fleet_vda5050_bridge --symlink-install
```
Needs (all already on the laptop): Mosquitto 2.0, `python3-paho-mqtt` 1.5, `python3-jsonschema` 3.2,
`ros-humble-rmw-cyclonedds-cpp`, `nav2_msgs`, `std_srvs`.

## 4. Run it by hand (everything on the laptop)

**Every terminal first:** `source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh`
(CycloneDDS restricted to 127.0.0.1, domain 0 — overrides the Wi-Fi CycloneDDS / Zenoh settings of `~/.bashrc`).
Do not `source … | tail` — a pipe runs it in a subshell and the settings are lost.

```bash
# T1 - watch the wire (every VDA 5050 message is schema-checked)
ros2 run fleet_vda5050_bridge mqtt_monitor --hide visualization      # or: mosquitto_sub -t 'uagv/#' -t 'fms/#' -v
# T2 - fake robots (until the real robot side exists)
ros2 run fleet_vda5050_bridge mock_agv
# T3 - the laptop side: talker + listener
ros2 launch fleet_vda5050_bridge bridge.launch.py

# T4 - robots -> laptop: read what RMF / the dashboard will read
ros2 topic echo /limo2_status limo_msgs/msg/LimoStatus                       # battery_voltage
ros2 topic echo /hiwonder1/battery_status std_msgs/msg/UInt16                # mV
ros2 topic echo --qos-durability transient_local --qos-reliability reliable /limo2/amcl_pose
ros2 topic echo --qos-durability transient_local --qos-reliability reliable /limo2/jack_state
ros2 run tf2_ros tf2_echo map hiwonder2_base_footprint
ros2 topic echo /vda5050/robot_states                                         # JSON per robot

# T5 - laptop -> robots: act as RMF / dashboard
ros2 run fleet_vda5050_bridge mock_rmf navigate limo1 1.0 2.9 0             # -> result: SUCCEEDED
ros2 run fleet_vda5050_bridge mock_rmf jack limo2 up                         # -> pick
```
Stop with Ctrl+C in each terminal.

## 5. Tests and results (2026-10-12, laptop, home Wi-Fi, no robots)

```bash
cd ~/ros2_fleet/src/vda5050_connector/laptop_side/fleet_vda5050_bridge
python3 -m pytest -q test/                          # unit tests
ros2 run fleet_vda5050_bridge e2e_talker            # laptop -> robots
bash test/integration/test_link_loss.sh             # broker / robot loss
ros2 run fleet_vda5050_bridge e2e_listener          # robots -> laptop, judged by the real adapters
ros2 run fleet_vda5050_bridge e2e_rmf               # the REAL Open-RMF + bridge + fake robots (~1.5 min)
```
Each runner stops everything it started, also on Ctrl+C, and refuses to start if bridge / RMF processes already run.

| Test | Result |
|---|---|
| **Unit**: builders vs official schemas, outcome rules, talker logic, listener acceptance rules + conversions | **44 / 44** |
| **Talker e2e**: leg, 2nd leg, cancel, preemption, delivery (drive → pick → 2nd pick refused → drive → drop), pick refused while driving, robot failure + recovery, initialpose, goal_pose, order never accepted, offline robot | **16 / 16** + MQTT traffic **12 / 12** (≈950 msgs, all schema-valid) |
| **Link loss**: broker killed → goals rejected; back → reconnect by themselves → goal OK; robot killed → Last Will → rejected | **7 / 7** |
| **Listener e2e**, judged by the REAL `RobotAPI` of limo1/limo2/hiwonder/turtlebot adapters: exact poses; SoC = robot % (also from `batteryCharge` only); cov gate (0.97 passes, 0.3 → 0.7 withheld); jack `0`; amcl_pose latched; 12 invalid/impostor/wrong-version/non-JSON messages per robot dropped and never in TF; moving robot tracked (lag ≤ 0.1 m); robot killed → offline, jack `OFFLINE`, TF stops; restarted → back | **36 / 36** |
| **Real Open-RMF loop**: 4 adapters register 5/5 robots through the bridge; 3 patrols completed (auction: limo1, limo2, hiwonder1); pallet delivery 1 → 2 awarded to limo2 only and completed (payload_handler → jack_up/down → VDA pick/drop; jack `0 → MOVING_UP → 1 → MOVING_DOWN → 0`); small_box rejected (`failed_to_assign`, reason from limo2's payload_capability); all robots back on their docks (RMF `/fleet_state_update`); 2 057 MQTT messages all schema-valid; no traceback while running | **14 / 14** |
| DDS isolation: bridge sockets only on 127.0.0.1 / DDS ports, MQTT to localhost, no DDS multicast on Wi-Fi | verified |

Bugs and findings from these tests (all fixed in the bridge unless noted):
* rclpy forbids one log call site to change severity → crashed the talker (explicit branches now); one failing
  callback could kill the node (every callback guarded).
* headerId restart right after a previous start was dropped (now: 0 = restart, reset on `connection ONLINE`).
* Two MQTT clients with the same id kick each other off and the broker fires a Last Will each time — a death
  notice older than the newest data no longer marks the robot offline. (Cause here: an e2e run interrupted with
  Ctrl+C left its children running — the runners now always clean up.)
* **For the dashboard later (not changed):** RMF's dispatcher publishes `/dispatch_states` VOLATILE
  (`ServicesQoS().reliable()`); `fleet_bridge.py` subscribes it TRANSIENT_LOCAL, which DDS treats as incompatible —
  after a move to CycloneDDS the dashboard would see no auction results until that subscription is made volatile.
* The RMF fleet adapters print `ExternalShutdownException` tracebacks when stopped with Ctrl+C (their own spin
  threads) — harmless, existing behaviour.

## 6. Design decisions (and why)
* **One RMF leg per order, fully released** — RMF EasyFullControl hands out one destination at a time; releasing
  nothing beyond it keeps the "no blind driving" rule (a robot that loses the link can at most finish this leg).
* **cancelOrder before every new order on a busy robot** — the standard rejects a new `orderId` while one runs.
* **pick/drop as a one-node order** — spec 6.8.1 allows pick/drop only on nodes/edges.
* **Robot pose for node 0** — spec 6.6: the first node must be where the AGV is.
* **Heartbeat outside `uagv/`** — not part of VDA 5050; kept in `fms/v1/…` so standard tools ignore it.
* **Pure-Python core (`vda5050/`, `talker.py`)** — testable without ROS/broker and reusable on the robot side.

## 7. Open points
* Robot side (InOrbit connector + our adapter, or our own node) — next step: robot ROS (localhost) → VDA 5050 JSON
  → MQTT to the laptop broker; heartbeat `fms/v1/heartbeat/<fleet>` → local `/rmf_fleet_heartbeat` for the watchdog.
* For real robots the laptop broker must listen on the Fleet LAN (`listener 1883 0.0.0.0`, see top README).
* Real robots: InOrbit reports `informations` (not `information`) and `validationOrder` (not `validationError`);
  `state_eval.py` already accepts both naming variants of rejections.
* MQTT is anonymous on the laptop broker (fine on the closed Fleet LAN for the pilot; add user/password later).
