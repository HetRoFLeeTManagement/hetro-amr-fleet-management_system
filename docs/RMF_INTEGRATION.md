# Connecting the dashboard to the live fleet

> **Status (branch `feature/system-control`):** this plan is implemented — see the main [README](../README.md) §3–§4 for how the live dashboard connects to the robots and RMF.

The dashboard talks to a backend only through `FleetAdapter` (`dashboard/src/adapters/FleetAdapter.ts`).
Today that is the simulator. This guide describes the live adapter: what to run on the fleet side,
which topics feed which part of the UI, and how operator commands map to RMF and Nav2.

Facts marked **(verified)** come from the live system description in `FLEET_README.md`
(2026-10-03). Items marked **(check)** must be confirmed against your RMF / ROS build before use.

## 1. Live system (verified)

```
robots (limo1, limo2, hiwonder1, hiwonder2, turtlebot1)
  Nav2 + AMCL + rmf_watchdog, each with its own Zenoh router (:7447)
        │  one TCP link per robot
        ▼
hub laptop pop-os 192.168.0.140 — Zenoh router :7447
  rmf_traffic_schedule · rmf_task_dispatcher · limo / hiwonder / turtlebot fleet adapters
  ◀── the dashboard's data source
```

* ROS 2 Humble, `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, `ROS_DOMAIN_ID=0`, no DDS. Any ROS node on the
  hub must use the `zenoh0` environment (client of `tcp/192.168.0.140:7447`).
* Robot topics live under `/<robot>/…`; frames are prefixed `<robot>_`; one global `/tf` rooted at `map`.

## 2. Getting ROS data into the browser

Browsers cannot speak Zenoh, so a bridge runs on the hub: **rosbridge** (JSON over WebSocket).

```bash
# on the hub, in a zenoh0 terminal
sudo apt install ros-humble-rosbridge-server      # once (check it is not already installed)
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
# → ws://192.168.0.140:9090
```

As of 2026-10-03 nothing was listening on :9090; start it before testing the live adapter.

The adapter speaks the rosbridge protocol directly (`{"op":"subscribe"|"publish"|"call_service", …}`)
over a `WebSocket`; no extra npm dependency is needed. QoS: request `durability: transient_local`
for latched topics (`/nav_graphs`, `/<robot>/map`, `/<robot>/amcl_pose`).

## 3. Data: topic → dashboard

| Dashboard | Source | Notes |
|---|---|---|
| Robot pose, status, battery, task id | **`/fleet_state_update`** (std_msgs/String, JSON) (verified) | `data.robots[name]` → `status` ("idle", "charging", "working"…), `battery` (0–1, already normalised for every robot type), `location {map, x, y, yaw}`, `task_id`, `issues`. ~2 Hz per fleet; the UI interpolates. |
| Faster pose (optional) | `/tf`: `map → <robot>_base_footprint` (`limo1_base_link` for limo1) (verified) | 10–30 Hz if 2 Hz looks too coarse. |
| Robot mode detail | `/fleet_states` (rmf_fleet_msgs/FleetState) (verified) | `mode`: 0 idle, 1 charging, 2 moving, 3 paused, 4 waiting, 5 emergency, 6 going home, 7 docking, 8 adapter error. Also `path` for the planned route. |
| Task cards | **`/task_state_update`** (JSON) (verified) | status, phases, assigned robot, progress. Follow each `task_id`. |
| Task accepted / rejected | `/task_api_responses` (verified) | reply to every request; show rejections (e.g. unknown waypoint). |
| Auction winner | `/dispatch_states` (rmf_task_msgs/DispatchStates) (verified) | which fleet won which task. |
| Per-fleet bids (optional) | `/rmf_task/bid_response` (check) | internal topic; contains each fleet's proposal (robot, finish time). The UI shows `cost`; for live data show finish time instead. |
| Nav graph | `/nav_graphs` (rmf_building_map_msgs/Graph, latched) (verified) | vertices `{x, y, name, params}`, edges `{v1_idx, v2_idx, edge_type}` (check field names with `ros2 interface show rmf_building_map_msgs/msg/Graph`). Feed into `core/site.ts`. |
| Map image | `/<robot>/map` (nav_msgs/OccupancyGrid, latched) (verified) | ROS grids start at the **bottom-left**; flip rows so row 0 is the top, set `x0 = origin.x`, `y0 = −(origin.y + height·resolution)`. All robots share the same map. |
| Robot topics in the details panel | `/<robot>/odom`, `/<robot>/scan`, battery topic (verified) | rates from message timestamps. |
| Fleet adapters alive | `/rmf_fleet_heartbeat` (std_msgs/Header, `frame_id` = fleet) (verified) | missing heartbeat → mark that fleet disconnected. |

Every pose from ROS goes through `fromRosPose()` (y and yaw negated) before reaching the sink.

## 4. Commands: dashboard → fleet

| Dashboard action | Live implementation |
|---|---|
| Create task | publish `/task_api_requests` (rmf_task_msgs/ApiRequest, RELIABLE + TRANSIENT_LOCAL), `request_id` unique, `json_msg` = `{"type":"dispatch_task_request","request":{"category":"patrol","description":{"places":[<RMF names>],"rounds":1},"requester":"dashboard"}}` (verified — same as `wms_v2.py`). Use `MapNode.name`, never the display label. |
| Cancel all tasks | one `{"type":"cancel_task_request","task_id":…}` per active task on `/task_api_requests` (check schema). |
| All to docks | cancel all tasks; every fleet config has `finishing_request: "charge"`, so idle robots return to their docks on their own (verified). |
| Robot / global E-STOP | **No RMF-standard stop is wired up yet.** Recommended: extend the robot-side `rmf_watchdog.py` (it already has a proven halt: cancel all Nav2 goals + hold zero `cmd_vel` at 20 Hz) to also halt on a `/<robot>/dashboard_estop` (std_msgs/Bool) and on a fleet-wide `/dashboard_estop`. Until then the live adapter must not show E-STOP buttons as working. |
| Developer: nav goal | publish `/<robot>/goal_pose` (geometry_msgs/PoseStamped, frame `map`) (verified topic). RMF does not know about it: cancel the robot's RMF task first and keep it out of bidding (check whether your RMF build supports decommissioning a robot via the task API). |
| Developer: cancel goal | call `/<robot>/navigate_to_pose/_action/cancel_goal` with a zero goal id (= cancel all), as the watchdog does (verified). |
| Developer: pose estimate | publish `/<robot>/initialpose` (geometry_msgs/PoseWithCovarianceStamped, frame `map`, covariance x/y 0.25, yaw 0.068) (verified topic). |

## 5. Writing the adapter

1. Create `dashboard/src/adapters/rmf/RmfFleetAdapter.ts` implementing `FleetAdapter`.
2. In `connect(sink)`: open the rosbridge socket, `setFleet({connection:{source:'rmf', status:'connecting', …}})`,
   subscribe to the topics in section 3, build the `SiteMap` from `/nav_graphs` + `/map` and call
   `setMap`, then stream robots and tasks through `upsertAmrs` / `upsertTask`.
3. Map RMF fleets to `Fleet` entries and robot names to `Amr.id`; give each robot a fixed colour
   and its dock from the fleet config `charger` name.
4. Implement the commands from section 4. Report results with `sink.event(...)` so the operator sees
   accepted/rejected requests.
5. Reconnect with back-off; on disconnect set `connection.status = 'disconnected'` (the top bar
   turns red) and keep the last known state on screen.
6. Register it in `dashboard/src/adapters/index.ts` as `rmf`, then open
   `http://localhost:5173/?source=rmf`.

## 6. Site data to keep in sync

The dashboard ships its own copy of the map and nav graph for the simulator
(`dashboard/public/site/`). Whenever the graph is regenerated, run `npm run update-site` (see
`dashboard/public/site/README.md`). Known issues in the current fleet data:

* Waypoint **`33`** no longer exists (graph renumbered 2026-10-02); `wms_v2.py` still sends it and
  that task is rejected.
* Two versions of `caarlab_hall_edited.pgm` exist on the laptop; the dashboard uses the newer one
  from `~/caarlab_maps` (md5 `1eba0d3f…`). Make sure the robots run the same file.
* The fleet packages' Docker files and deploy README still describe CycloneDDS on domain 42; the
  live fleet is Zenoh on domain 0.

## 7. Commissioning checklist for the live adapter

1. rosbridge up; `/fleet_state_update` arrives in the browser; all five robots appear at their docks.
2. Map and graph from ROS line up with the simulator's copy.
3. Create a one-waypoint task; it is accepted, won by a fleet, executed, and the robot returns to its dock.
4. A task to an unknown waypoint shows the rejection.
5. Developer pose estimate on a parked robot moves it in RViz too.
6. Developer nav goal with the robot **elevated or in a clear area** first.
7. E-STOP only after the robot-side stop path from section 4 exists and has been drilled on hardware.
