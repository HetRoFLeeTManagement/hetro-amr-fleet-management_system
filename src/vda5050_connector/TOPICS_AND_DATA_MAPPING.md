# Topics and data mapping — robot ⇄ VDA 5050 / MQTT ⇄ laptop (Open-RMF + dashboard)

_Written 2026-10-08 from the code (read-only) of `~/ros2_fleet/src/{limo1_fleet,limo2_fleet,hiwonder_rmf_fleet,
turtlebot_rmf_fleet}` (`RobotClientAPI.py`, `fleet_adapter.py`, `payload_handler.py`, `payload_capability.py`, configs),
`*/robot_side/rmf_watchdog.py`, `limo2_fleet/esp32_jack/jack_server.py` and the dashboard
`~/hetro-amr-fleet-management_system/dashboard/server/fleet_bridge.py`. Nothing was changed in those files._

Background on VDA 5050 / MQTT: see `README.md` §1–2.

---

## 0. Names used in this document

| Robot | VDA `manufacturer` | VDA `serialNumber` | MQTT root | RMF fleet | Base frame (TF) | Battery topic (type, unit, SoC range) |
|---|---|---|---|---|---|---|
| limo1 | `AgileX` | `limo1` | `uagv/v2/AgileX/limo1/` | `limo1_fleet` | `limo1_base_link` | `/limo1/status` (`limo_msgs/LimoStatus.battery_voltage`, V, 9.9–12.6) |
| limo2 | `AgileX` | `limo2` | `uagv/v2/AgileX/limo2/` | `limo2_fleet` | `limo2_base_footprint` | **`/limo2_status`** (not namespaced; `LimoStatus`, V, 9.9–12.6) |
| hiwonder1 | `Hiwonder` | `hiwonder1` | `uagv/v2/Hiwonder/hiwonder1/` | `hiwonder_fleet` | `hiwonder1_base_footprint` | `/hiwonder1/battery_status` (`std_msgs/UInt16`, **mV**, 6.9–8.4 V) |
| hiwonder2 | `Hiwonder` | `hiwonder2` | `uagv/v2/Hiwonder/hiwonder2/` | `hiwonder_fleet` | `hiwonder2_base_footprint` | `/hiwonder2/battery_status` (UInt16, mV, 6.9–8.4 V) |
| turtlebot1 | `ROBOTIS` | `turtlebot1` | `uagv/v2/ROBOTIS/turtlebot1/` | `turtlebot_fleet` | `turtlebot1_base_footprint` | `/turtlebot1/battery_state` (`sensor_msgs/BatteryState.voltage`, V, 11.0–12.6) |

* `interfaceName` = `uagv`, protocol `version` = **`2.0.0`**, `mapId` = **`L1`** (the RMF map name; all robots share
  map `caarlab_hall_edited` in Nav2 frame `map`, so VDA x/y/theta = RMF x/y/yaw with no transform).
* `<r>` below = robot name (`limo1`, `limo2`, `hiwonder1`, `hiwonder2`, `turtlebot1`).

---

## 1. What crosses Wi-Fi today (over Zenoh) — full inventory

### 1.1 Robot → laptop
| # | Exact topic / interface on the robot | Type | Read on the laptop by | Used for |
|---|---|---|---|---|
| R1 | `/tf` transform **`map → <base frame>`** (via `<r>_odom`) | tf2_msgs/TFMessage | RMF adapter (`_tf_position`, rejects > 1 s old); dashboard (`pose()`, 10 Hz) | robot pose x, y, yaw |
| R2 | `/<r>/amcl_pose` (RELIABLE + TRANSIENT_LOCAL) | geometry_msgs/PoseWithCovarianceStamped | RMF adapter: **cov[0] > 0.5 ⇒ state withheld** (COV_GATE), fallback pose; dashboard: σxy, σyaw, "localized %" | trust in the pose |
| R3 | battery topic of §0 | LimoStatus / UInt16 / BatteryState | RMF adapter: SoC (registration waits for it); dashboard: volts + SoC | battery |
| R4 | `/<r>/navigate_to_pose` action: goal accept/reject, result status | nav2_msgs/action/NavigateToPose | RMF adapter (`_goal_response_callback`, `_goal_result_callback`: SUCCEEDED / ABORTED → 3 retries → replan / CANCELED) | leg finished / failed |
| R5 | `/limo2/jack_state` (latched, 1 Hz + on change) — limo2 only | std_msgs/String `0` `1` `MOVING_UP` `MOVING_DOWN` `UNKNOWN` `OFFLINE` | limo2 adapter: `payload_capability` (bid for pallets only when `0`) | jack position |
| R6 | `/limo2/jack_up`, `/limo2/jack_down` service **responses** | std_srvs/Trigger (success, message) | limo2 `payload_handler` → `/dispenser_results`, `/ingestor_results` | load / unload result |
| R7 | `/<r>/odom` | nav_msgs/Odometry | dashboard: speed (v, vx, vy, w) + "online" (arrived < 3 s) | velocity, liveness |
| R8 | `/<r>/scan` | sensor_msgs/LaserScan | dashboard: only arrival rate (Hz) + "online" | liveness |
| R9 | rates of odom / scan / amcl_pose / battery | (computed) | dashboard health panel | diagnostics |

### 1.2 Laptop → robot
| # | Exact topic / interface on the robot | Type | Sent by | Used for |
|---|---|---|---|---|
| L1 | `/<r>/navigate_to_pose` **goal** (map frame x, y, yaw) | NavigateToPose action | RMF adapter `navigate()` (one RMF leg at a time) | drive a leg |
| L2 | `/<r>/navigate_to_pose/_action/cancel_goal` | action cancel | RMF adapter `stop()`; dashboard E-STOP and "cancel goal" | stop |
| L3 | `/limo2/jack_up`, `/limo2/jack_down` **requests** | std_srvs/Trigger | limo2 `payload_handler` (on RMF `/dispenser_requests` = load, `/ingestor_requests` = unload) | lift / lower the pallet |
| L4 | `/rmf_fleet_heartbeat` (2 Hz, `frame_id` = fleet name) | std_msgs/Header | every RMF adapter | robot `rmf_watchdog.py`: > 3 s missing ⇒ cancel Nav2 goal + zero `/<r>/cmd_vel` |
| L5 | `/<r>/initialpose` | PoseWithCovarianceStamped | dashboard "set pose" (the RMF adapters create this publisher but never use it) | re-localize |
| L6 | `/<r>/goal_pose` | geometry_msgs/PoseStamped | dashboard "manual Nav2 goal" | manual drive (robots outside RMF) |

### 1.3 Stays local, never crosses Wi-Fi (unchanged by this project)
* **Robot:** Nav2 internals, AMCL, drivers, `/<r>/cmd_vel`, the robot's `/tf` tree, `/<r>/scan` data itself,
  `jack_server` ⇄ ESP32 serial, `rmf_watchdog.py` ⇄ local Nav2.
* **Laptop:** all Open-RMF topics — `/task_api_requests`, `/task_api_responses`, `/rmf_task/bid_*`, `/dispatch_states`,
  `/task_state_update`, `/fleet_state_update`, `/fleet_states`, `/rmf_traffic/*`, `/dispenser_*`, `/ingestor_*`,
  `/nav_graphs` — and the dashboard's subscriptions to them.

---

## 2. Robot → laptop: what the AMR side wraps, what the laptop side unwraps

Robot side = **reads local topics → fills the VDA 5050 JSON → publishes to MQTT**.
Laptop side = **receives the JSON → re-publishes the same ROS names on the laptop** ("transparent mirror", README §3),
so RMF adapters and dashboard keep their current subscriptions.

| # | Robot reads (local, exact name) | Wrapped into (MQTT topic → JSON field) | Laptop unwraps into (local ROS, exact name) | Consumer |
|---|---|---|---|---|
| R1 | TF `map → <base frame>` | `…/visualization` → `agvPosition {x, y, theta, mapId:"L1", positionInitialized}` **at 5 Hz**; also `…/state` → `agvPosition` | `/tf`: `map → <base frame>` stamped with the message `timestamp` | RMF adapter, dashboard |
| R2 | `/<r>/amcl_pose` covariance | `agvPosition.localizationScore` = `max(0, 1 − cov[0] / 1.0)` (standard field); display-only extras in `state.information[]`: `{infoType:"amclCovariance", infoReferences:[{referenceKey:"cov_xx", referenceValue:"…"}, {…"cov_yy"…}, {…"cov_yawyaw"…}]}` | `/<r>/amcl_pose` (RELIABLE + TRANSIENT_LOCAL) with `cov[0] = 1 − score` (score 0 ⇒ 1.0), cov[7]/cov[35] from the info entry | RMF COV_GATE (cov[0] > 0.5 ⇔ score < 0.5 — identical decision); dashboard |
| R3 | battery topic of §0 | `…/state` → `batteryState {batteryVoltage: V, batteryCharge: % (same V-range as today), charging: false}` | the **original typed topic**: `/limo1/status`, `/limo2_status` (`LimoStatus.battery_voltage`), `/hiwonderN/battery_status` (UInt16 = V × 1000), `/turtlebot1/battery_state` (`BatteryState.voltage`) | RMF adapter (computes SoC itself, unchanged), dashboard |
| R4 | local Nav2 `navigate_to_pose` result | `…/state` → `orderId`, `lastNodeId`, `lastNodeSequenceId`, `nodeStates[]`, `edgeStates[]`, `driving`, `errors[]` | `/<r>/navigate_to_pose` **action server on the laptop**: SUCCEEDED when `lastNodeId` = goal node and no node/edge states left; ABORTED on a FATAL error for this order; CANCELED after `cancelOrder` | RMF adapter (unchanged, incl. its 3× retry) |
| R5 | `/limo2/jack_state` | `…/state` → `loads[]` (empty = jack DOWN `0`; one entry `{loadType:"pallet", loadPosition:"jack"}` = UP `1`) + exact string in `information[] {infoType:"jackState", infoDescription:"0"}` | `/limo2/jack_state` (String, latched): `0`/`1` from `loads`, MOVING/UNKNOWN from the info entry, `OFFLINE` when `connection` ≠ ONLINE | `payload_capability` |
| R6 | `/limo2/jack_up` / `jack_down` response | `…/state` → `actionStates[] {actionId, actionType: pick/drop, actionStatus: FINISHED/FAILED, resultDescription}` | reply of the **service `/limo2/jack_up` / `/limo2/jack_down` served on the laptop** (success = FINISHED, message = resultDescription) | `payload_handler` (unchanged) |
| R7 | `/<r>/odom` twist | `…/visualization` → `velocity {vx, vy, omega}` | `/<r>/odom` (twist only, pose left empty, frame `<r>_odom`) | dashboard speed + online |
| R8 | `/<r>/scan` arrival rate | `…/state` → `information[] {infoType:"topicRates", infoReferences:[{referenceKey:"scan", referenceValue:"6.1"}, … odom, amcl_pose, battery (Hz)]}` | not re-published; rates passed to the dashboard later | dashboard health |
| R9 | link alive | `…/connection` (QoS 1, retained): `ONLINE` / `OFFLINE`, Last Will `CONNECTIONBROKEN` | robot shown offline; mirrored topics stop; `jack_state` → `OFFLINE` | dashboard, RMF (stale TF ⇒ adapter stops reporting) |

Rates: `visualization` 5 Hz (RMF adapter loop runs at 10 Hz and rejects TF older than 1 s); `state` on every event
(spec) + every 1 s; `connection` on change. Estimated traffic ≈ 3–4 KB/s per robot.

---

## 3. Laptop → robot: what the laptop side wraps, what the AMR side unwraps

| # | Laptop receives (local, exact name) | Wrapped into (MQTT topic → JSON) | Robot unwraps into (local, exact name) |
|---|---|---|---|
| L1 | goal on the mirrored action server `/<r>/navigate_to_pose` (from the RMF adapter) | `…/order`: new `orderId`, `orderUpdateId 0`, **node seq 0** = current pose (released), **edge seq 1** (released, `maxSpeed` = RMF speed limit if set), **node seq 2** = goal `{x, y, theta, mapId:"L1", allowedDeviationXY 0.15}` (released). Only this leg is released. | local `/<r>/navigate_to_pose` goal (map frame) |
| L1b | a new goal while an order is still running (RMF re-plan / preempt) | `…/instantActions` `cancelOrder` → wait until `state` shows idle → new `order` (VDA does not allow replacing a running order with a new `orderId`) | Nav2 goal cancelled, then the new goal |
| L2 | cancel of `/<r>/navigate_to_pose` (RMF `stop()`, dashboard cancel / E-STOP) | `…/instantActions` → `{actionType:"cancelOrder", blockingType:"HARD"}` | cancel the local Nav2 goal |
| L3 | call of the mirrored service `/limo2/jack_up` (`jack_down`) by `payload_handler` | `…/order`: one-node order at the current waypoint, node action **`pick`** (`drop`) `blockingType:"HARD"`, params `loadType=pallet`, `lhd=jack` (pick/drop are **not** allowed as instant actions in VDA 5050 2.0) | local `/limo2/jack_up` (`jack_down`) — `jack_server.py` unchanged, still enforces its saved-state rules |
| L4 | `/rmf_fleet_heartbeat` (frame_id = fleet) | **extension, outside the VDA namespace:** `fms/v1/heartbeat/<fleet>` (QoS 0, 2 Hz, not retained) | the robot side re-publishes `/rmf_fleet_heartbeat` locally **only while** MQTT is connected **and** laptop heartbeats arrive → `rmf_watchdog.py` unchanged |
| L5 | `/<r>/initialpose` (dashboard) | `…/instantActions` → `initPosition {x, y, theta, mapId:"L1", lastNodeId:""}` | local `/<r>/initialpose` (σ 0.5 m / 15°, as the dashboard sends today) |
| L6 | `/<r>/goal_pose` (dashboard manual goal) | one-leg `…/order` (as L1) | local `/<r>/navigate_to_pose` |
| L7 | dashboard E-STOP (future, better than cancel) | `…/instantActions` → `startPause` / `stopPause` | pause/resume: cancel Nav2 + hold zero velocity, resume the leg |
| L8 | on start-up / on demand | `…/instantActions` → `stateRequest`, `factsheetRequest` | publish state / factsheet now |

---

## 4. Safety: keeping "no blind driving"

* Today: adapters publish `/rmf_fleet_heartbeat` over Zenoh → each robot's `rmf_watchdog.py` halts the robot 3 s after
  it stops.
* VDA 5050 alone would let a robot finish its released base after a link loss (spec §6.2). Our design:
  1. release **one RMF leg per order** (L1) — at most the current leg could be finished;
  2. laptop publishes `fms/v1/heartbeat/<fleet>` at 2 Hz; the robot side turns it back into the local
     `/rmf_fleet_heartbeat` only while it is fresh and MQTT is connected → **the existing watchdog stops the robot
     within 3 s** of a link, broker or laptop failure (no change to `rmf_watchdog.py`);
  3. MQTT keep-alive on the robot side 5 s (InOrbit default 60 s — must be lowered), so the broker publishes the
     robot's `CONNECTIONBROKEN` quickly.

---

## 5. Complete MQTT topic list

Per robot (replace `<mfr>/<sn>` with `AgileX/limo1`, `AgileX/limo2`, `Hiwonder/hiwonder1`, `Hiwonder/hiwonder2`,
`ROBOTIS/turtlebot1`):

| MQTT topic | Publisher → subscriber | QoS / retained |
|---|---|---|
| `uagv/v2/<mfr>/<sn>/order` | laptop → robot | 0 |
| `uagv/v2/<mfr>/<sn>/instantActions` | laptop → robot | 0 |
| `uagv/v2/<mfr>/<sn>/state` | robot → laptop | 0 |
| `uagv/v2/<mfr>/<sn>/visualization` | robot → laptop | 0 |
| `uagv/v2/<mfr>/<sn>/connection` | robot → laptop (+ broker Last Will) | 1, retained |
| `uagv/v2/<mfr>/<sn>/factsheet` | robot → laptop | 0 |

Fleet-level extension (not VDA 5050): `fms/v1/heartbeat/limo1_fleet`, `fms/v1/heartbeat/limo2_fleet`,
`fms/v1/heartbeat/hiwonder_fleet`, `fms/v1/heartbeat/turtlebot_fleet` (laptop → robots, QoS 0, 2 Hz).

Robot-local ROS names created by InOrbit's connector (for reference): `/uagv/v1/<mfr>/<sn>/{order, instantActions,
state, visualization, connection, factsheet}` and adapter interfaces `/vda5050/<mfr>/<sn>/adapter/{nav_to_node,
vda_action, get_state, supported_actions}`.

---

## 6. JSON examples (limo2)

**visualization** (robot → laptop, 5 Hz)
```json
{"headerId": 4211, "timestamp": "2026-10-08T09:15:02.40Z", "version": "2.0.0",
 "manufacturer": "AgileX", "serialNumber": "limo2",
 "agvPosition": {"x": 1.84, "y": 3.71, "theta": 3.12, "mapId": "L1",
                 "positionInitialized": true, "localizationScore": 0.97},
 "velocity": {"vx": 0.21, "vy": 0.0, "omega": 0.05}}
```

**state** (robot → laptop, on events + 1 s) — carrying the pallet, last leg done
```json
{"headerId": 812, "timestamp": "2026-10-08T09:15:03.00Z", "version": "2.0.0",
 "manufacturer": "AgileX", "serialNumber": "limo2",
 "orderId": "limo2-7f3c", "orderUpdateId": 0, "lastNodeId": "limo2-7f3c-goal", "lastNodeSequenceId": 2,
 "nodeStates": [], "edgeStates": [], "driving": false, "paused": false, "newBaseRequest": false,
 "agvPosition": {"x": 2.00, "y": 3.75, "theta": 3.14, "mapId": "L1", "positionInitialized": true, "localizationScore": 0.97},
 "velocity": {"vx": 0.0, "vy": 0.0, "omega": 0.0},
 "batteryState": {"batteryCharge": 71.0, "batteryVoltage": 11.82, "charging": false},
 "loads": [{"loadType": "pallet", "loadPosition": "jack"}],
 "actionStates": [{"actionId": "limo2-pick-91a2", "actionType": "pick", "actionStatus": "FINISHED", "resultDescription": "UP done 3.51 s"}],
 "operatingMode": "AUTOMATIC", "errors": [],
 "information": [{"infoType": "jackState", "infoLevel": "INFO", "infoDescription": "1"}],
 "safetyState": {"eStop": "NONE", "fieldViolation": false}}
```

**order** (laptop → robot) — one RMF leg
```json
{"headerId": 57, "timestamp": "2026-10-08T09:14:40.00Z", "version": "2.0.0",
 "manufacturer": "AgileX", "serialNumber": "limo2",
 "orderId": "limo2-7f3c", "orderUpdateId": 0,
 "nodes": [
  {"nodeId": "limo2-7f3c-start", "sequenceId": 0, "released": true, "actions": [],
   "nodePosition": {"x": 0.62, "y": 3.74, "theta": 3.14, "mapId": "L1"}},
  {"nodeId": "limo2-7f3c-goal", "sequenceId": 2, "released": true, "actions": [],
   "nodePosition": {"x": 2.00, "y": 3.75, "theta": 3.14, "mapId": "L1", "allowedDeviationXY": 0.15}}],
 "edges": [
  {"edgeId": "limo2-7f3c-e1", "sequenceId": 1, "released": true, "startNodeId": "limo2-7f3c-start",
   "endNodeId": "limo2-7f3c-goal", "maxSpeed": 0.25, "actions": []}]}
```

**order** (laptop → robot) — load at the pick-up (RMF `/dispenser_requests` → `/limo2/jack_up`)
```json
{"headerId": 58, "timestamp": "2026-10-08T09:14:52.00Z", "version": "2.0.0",
 "manufacturer": "AgileX", "serialNumber": "limo2",
 "orderId": "limo2-pick-91a2", "orderUpdateId": 0,
 "nodes": [{"nodeId": "limo2-pick-91a2-here", "sequenceId": 0, "released": true,
            "nodePosition": {"x": 2.00, "y": 3.75, "theta": 3.14, "mapId": "L1"},
            "actions": [{"actionId": "limo2-pick-91a2", "actionType": "pick", "blockingType": "HARD",
                         "actionParameters": [{"key": "loadType", "value": "pallet"}, {"key": "lhd", "value": "jack"}]}]}],
 "edges": []}
```

**instantActions** (laptop → robot) — stop
```json
{"headerId": 59, "timestamp": "2026-10-08T09:15:10.00Z", "version": "2.0.0",
 "manufacturer": "AgileX", "serialNumber": "limo2",
 "actions": [{"actionId": "cancel-0bd4", "actionType": "cancelOrder", "blockingType": "HARD"}]}
```

**connection** (robot → laptop, retained; the Last Will carries `CONNECTIONBROKEN`)
```json
{"headerId": 3, "timestamp": "2026-10-08T09:00:00.00Z", "version": "2.0.0",
 "manufacturer": "AgileX", "serialNumber": "limo2", "connectionState": "ONLINE"}
```

**heartbeat extension** (laptop → robots, topic `fms/v1/heartbeat/limo2_fleet`)
```json
{"fleet": "limo2_fleet", "seq": 10234, "timestamp": "2026-10-08T09:15:03.50Z"}
```

---

## 7. Conversions (one place, so robot and laptop agree)

| Quantity | Robot (wrap) | Laptop (unwrap) |
|---|---|---|
| pose | TF `map → base` → x, y, theta = yaw (rad, −π…π) | `/tf` `map → base`, same values |
| localization | `score = clamp(1 − cov[0]/1.0, 0, 1)` | `cov[0] = 1 − score` (score 0 ⇒ 1.0) — keeps the RMF gate `cov[0] > 0.5` exact |
| battery % | `(V − V_empty)/(V_full − V_empty)` × 100, ranges of §0 | adapters keep converting the re-created voltage themselves |
| hiwonder battery | UInt16 mV → V for `batteryVoltage` | V × 1000 → UInt16 |
| timestamps | ROS stamp → ISO 8601 UTC, 10 ms resolution | ISO → ROS time (chrony sync stays needed for the 1 s TF freshness check) |
| jack | `0` → `loads: []`, `1` → one `pallet` load, others → info entry | back to the exact string |

---

## 8. Open points to decide before the adapters are written
1. **Robot side engine:** InOrbit `vda5050_connector` as-is (+ our Python adapter), with its gaps (README §4), or our
   own compact robot node (we only need one-leg orders, `pick`/`drop`, `cancelOrder`, `initPosition`, pause).
2. **Laptop side:** "transparent mirror" bridge (no change to the RMF adapters / dashboard) vs. native MQTT inside
   each `RobotClientAPI.py`; and whether the bridge uses `vda5050_core`'s master or a thin paho layer.
3. During the pilot the mirrored names clash with the real ones while the robot's Zenoh link is still up → pilot
   with a prefix (e.g. `/vda/limo1/...`) or cut that one robot's Zenoh link.
4. MQTT broker security (anonymous on the Fleet LAN for the pilot; user/password + ACL later).
