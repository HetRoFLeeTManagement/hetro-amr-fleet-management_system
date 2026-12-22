# AMR Fleet over Zenoh + Open-RMF — how it is wired

_Last verified live: 2026-10-03. Laptop `pop-os` = 192.168.0.140 (Wi-Fi "Fleet", 192.168.0.0/24)._

## 1. Big picture

```
  robot (limo1)                     robot (hiwonder1)                 robot (turtlebot1)
  ┌──────────────────────┐          ┌──────────────────────┐          ┌──────────────────────┐
  │ drivers, Nav2, AMCL  │          │ drivers, Nav2, AMCL  │          │ drivers, Nav2, AMCL  │
  │ rmf_watchdog         │          │ rmf_watchdog         │          │ rmf_watchdog         │
  │   │ (local only)     │          │   │                  │          │   │                  │
  │ rmw_zenohd  :7447 ───┼──┐   ┌───┼─ rmw_zenohd  :7447   │      ┌───┼─ rmw_zenohd  :7447   │
  └──────────────────────┘  │   │   └──────────────────────┘      │   └──────────────────────┘
          (limo2, hiwonder2 │   │     exactly the same)           │
                            ▼   ▼                                 ▼
                ┌──────────────────────────────────────────────────────┐
                │ LAPTOP 192.168.0.140   rmw_zenohd :7447 (the hub)    │
                │   rmf_traffic_schedule, rmf_task_dispatcher          │
                │   limo / hiwonder / turtlebot fleet adapters         │
                │   RViz, wms_v2.py, DASHBOARD (any ROS 2 node here)   │
                └──────────────────────────────────────────────────────┘
```

* **Middleware:** ROS 2 Humble with **rmw_zenoh** (`RMW_IMPLEMENTATION=rmw_zenoh_cpp`) on every machine,
  built from source (`ros2/rmw_zenoh`, branch `humble`, **Zenoh 1.8.0**). No DDS, no multicast.
  `ROS_DOMAIN_ID=0` everywhere.
* **One router per host.** Each robot runs its **own** Zenoh router; the robot's nodes talk only to that
  local router, so robot-internal traffic (Nav2 ↔ AMCL ↔ drivers, TF, scans) never crosses Wi-Fi.
  Each robot router opens **one TCP link to the laptop router** (`tcp/192.168.0.140:7447`); everything the
  laptop sees from a robot, and everything RMF sends to it, goes through that link.
* **Router-to-router links reconnect by themselves** after a Wi-Fi drop; robot navigation keeps running.
* **Clock sync:** the laptop runs `chrony` as NTP server (`allow 192.168.0.0/24`); every robot points
  `systemd-timesyncd` at `NTP=192.168.0.140`. Zenoh misbehaves above ~500 ms skew; the launcher refuses
  to start a robot more than 400 ms off.
* **Wi-Fi power-save is OFF** on every robot (NetworkManager `wifi.powersave = 2`).

## 2. The routers

### Laptop router — `~/Desktop/robust_zenohd.sh`
Runs `ros2 run rmw_zenoh_cpp rmw_zenohd` (listens on `tcp/[::]:7447`) in an **auto-restart loop**,
log `~/robust_zenohd.log`. Settings:
* `transport/link/tx/queue/congestion_control/block/wait_before_close = 1 s` — if one robot's Wi-Fi link
  clogs, the router drops just that link after 1 s (default 5 s stalled the whole fleet longer than the
  robots' 3 s RMF watchdog — incident 2026-09-29).
* `RUST_LOG=info,zenoh::net::routing::dispatcher::pubsub=off` (silences a per-message clock-skew log).
* Started automatically by `Fleet_Zenoh.sh start`. **Never start a second router by hand** — port 7447
  can only have one owner.

### Robot routers — `~/Desktop/fleet_zenoh/robot_zenoh.sh` (copied onto each robot on every start)
```
ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/0.0.0.0:7447"];
                       connect/endpoints=["tcp/192.168.0.140:7447"];
                       transport/link/tx/queue/congestion_control/block/wait_before_close=1000000'
ros2 run rmw_zenoh_cpp rmw_zenohd
```
Every ROS node on the robot then runs as a **client of its local router**:
`ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/localhost:7447"];scouting/multicast/enabled=false'`
(peer mode deadlocked a Nav2 node at startup on limo2, so clients only).

### Laptop tools (RViz, RMF, ros2 CLI, dashboard)
Client of the laptop router — the `zenoh0` alias in `~/.bashrc`:
```
source /opt/ros/humble/setup.bash && source ~/ros2_fleet/install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/192.168.0.140:7447"]'
ros2 daemon stop      # once, after switching RMW, or the CLI shows stale topics
```

## 3. Launching — `~/Desktop/Fleet_Zenoh.sh`
```
./Fleet_Zenoh.sh start                      # laptop router + all 5 robots
./Fleet_Zenoh.sh start --robots limo1,turtlebot1
./Fleet_Zenoh.sh status | stop | router-stop
```
Robot inventory (IPs found by MAC, users, passwords, containers) lives in `~/Desktop/fleet_common.sh`
and `~/.limo_fleet_credentials`. For each robot, **in parallel**:
1. clock check (NTP offset, must be < 400 ms)
2. `docker start <container>` (no-op if already running) and copy in the latest `robot_zenoh.sh`
3. stop any old stack (all ROS / Zenoh processes of that robot)
4. **1/4 router** → **2/4 bringup** (drivers) → **3/4 navigation** (waits for Nav2 "Managed nodes are
   active") → **4/4 RMF watchdog**, then prints `RESULT: OK` or `FAIL <reason>`
Robot logs: `<workspace>/zenoh_logs/{router,hw,nav,watchdog}.log`.

**RMF watchdog** (`rmf_watchdog.py` on each robot): fleet adapters publish a 2 Hz heartbeat on
`/rmf_fleet_heartbeat` (`frame_id` = fleet name). If a robot misses its fleet's heartbeat for 3 s it
cancels the Nav2 goal and holds `cmd_vel` at zero ("no blind driving"); it resumes when the heartbeat returns.

**Health tools:** `~/Desktop/Monitor_Network.sh [min]` (ping/Wi-Fi/data-gap/router-drop monitor, logs in
`~/ros2_fleet/log/netmon_*`), `~/ros2_fleet/tools/rmf_chain_monitor.py` (RMF→Nav2 latency per leg).

## 4. The robots

| Robot | IP / login | Runs in | Workspace | Bringup → Nav launch | Dock (map x, y, yaw) | Battery topic |
|---|---|---|---|---|---|---|
| **limo1** (AgileX Limo Pro, Jetson) | 192.168.0.179 `agilex` | container `limo1_humble` | `/workspace` | `limo_bringup limo_start` → `limo1_navigation` | (0, 2.90, 180°) | `/limo1/status` (`limo_msgs/LimoStatus.battery_voltage`, V) |
| **limo2** (Limo Pro, Jetson JP6) | 192.168.0.141 `agilex` | bare metal | `~/agilex_ws` | `limo_bringup limo_start` → `limo2_navigation` | (0, 3.75, 180°) | **`/limo2_status`** (not namespaced!) |
| **hiwonder1** (MentorPi, Pi 5) | 192.168.0.106 `hiwonder1` | container `hiwonder_1` | `/home/ros2_hiwonder` | `hiwonder_controller hiwonder1_start` → `hiwonder_navigation navigation` | (0, 4.60, 180°) | `/hiwonder1/battery_status` (`std_msgs/UInt16`, **mV**, 2S pack 6.9–8.4 V) |
| **hiwonder2** (MentorPi mecanum) | 192.168.0.197 `hiwonder1` | container `hiwonder_1` | `/home/ros2_hiwonder` | `mecanum_bringup` → `navigation_mecanum` (heading-lock: never rotates) | (0, 5.40, −90°) | `/hiwonder2/battery_status` (UInt16 mV) |
| **turtlebot1** (TB3 burger, Pi 5) | 192.168.0.246 `rohith` | container `turtlebot3_core` | `/root/turtlebot3_ws` | `turtlebot3_bringup turtlebot1_start` → `turtlebot3_navigation2 turtlebot1_navigation` | (0, 6.25, 180°) | `/turtlebot1/battery_state` (`sensor_msgs/BatteryState`, V, 3S 11.0–12.6 V) |

Common to all: Nav2 Humble 1.1.20, AMCL on the shared map `caarlab_hall_edited` with a keepout mask,
**topics under `/<robot>/`**, **frames prefixed `<robot>_`** (`limo1_odom`, `hiwonder2_base_footprint`, …)
on the **one global `/tf` tree** rooted at `map`. Base frames: `limo1_base_link`, all others
`<robot>_base_footprint`.

| Fleet (RMF) | Robots | Package / config | Speed in RMF |
|---|---|---|---|
| `limo1_fleet` | limo1 | `~/ros2_fleet/src/limo1_fleet` | 0.25 m/s |
| `limo2_fleet` | limo2 | `~/ros2_fleet/src/limo2_fleet` | 0.25 m/s |
| `hiwonder1_fleet` | hiwonder1 | `~/ros2_fleet/src/hiwonder1_fleet` | see its config |
| `hiwonder2_fleet` | hiwonder2 | `~/ros2_fleet/src/hiwonder2_fleet` | see its config |
| `turtlebot1_fleet` | turtlebot1 | `~/ros2_fleet/src/turtlebot1_fleet` | 0.22 m/s |

(Since 2026-12-22 every robot is its own RMF fleet with its own adapter.)

All three use the same nav graph `nav_graph/0.yaml` (76 waypoints, generated from
`~/ros2_fleet/mapy/caar_lab hall/rmf_map/`).

## 5. Topics per robot (live, `ros2 topic list -t`)

All names below are relative to `/<robot>/`. Message types in brackets.

### Common to every robot (Nav2 + sensors)
| Topic | Type | What it is |
|---|---|---|
| `scan` | sensor_msgs/LaserScan | lidar (~10 Hz; limo2 ~6 Hz) |
| `odom` | nav_msgs/Odometry | odometry used by Nav2 (EKF output on Limo/Hiwonder) |
| `imu` | sensor_msgs/Imu | IMU |
| `joint_states` | sensor_msgs/JointState | wheel joints |
| `amcl_pose` | geometry_msgs/PoseWithCovarianceStamped | localized pose in `map` (published on AMCL updates, latched) |
| `particle_cloud` | nav2_msgs/ParticleCloud | AMCL particles |
| `initialpose` | geometry_msgs/PoseWithCovarianceStamped | **write** here to (re)localize |
| `goal_pose` | geometry_msgs/PoseStamped | **write** here for a manual Nav2 goal (RViz tool) |
| `cmd_vel` | geometry_msgs/Twist | final velocity command to the base |
| `plan` | nav_msgs/Path | global path of the current goal |
| `transformed_global_plan` | nav_msgs/Path | path segment the controller is following |
| `map`, `keepout_filter_mask` | nav_msgs/OccupancyGrid | map and keepout zones (latched) |
| `global_costmap/costmap`, `local_costmap/costmap` | nav_msgs/OccupancyGrid | costmaps (+ `_raw`, `_updates`, `footprint`, `published_footprint`) |
| `costmap_filter_info` | nav2_msgs/CostmapFilterInfo | keepout filter config |
| `behavior_tree_log` | nav2_msgs/BehaviorTreeLog | Nav2 BT activity (recoveries etc.) |
| `speed_limit` | nav2_msgs/SpeedLimit | Nav2 speed limit input |
| `robot_description` | std_msgs/String | URDF |
| `bond`, `*/transition_event` | bond/Status, lifecycle_msgs/TransitionEvent | Nav2 lifecycle internals |

Actions (not in the topic list): `/<robot>/navigate_to_pose` (nav2_msgs/action/NavigateToPose) — this is
what the RMF fleet adapters call.

### Robot-specific extras
* **limo1** (46 topics): `status` [limo_msgs/LimoStatus] (battery, motion mode, errors), `cmd_vel_smoothed`,
  `odometry/filtered`, `set_pose`, `map_updates`, `ydlidar_ros2_driver_node/transition_event`
* **limo2** (44 topics): same as limo1 **but** its status is the global **`/limo2_status`**
* **hiwonder1 / hiwonder2** (52 each): `battery_status` [std_msgs/UInt16, mV], `odom_raw` (wheel odometry
  before EKF), `cmd_vel_nav`, `cmd_vel_teleop`, `local_plan`, `plan_smoothed`, `set_motor`
  [hiwonder_msgs/MotorsState], `set_odom` [geometry_msgs/Pose2D], `imu_enable_reception`, `preempt_teleop`
* **turtlebot1**: `battery_state` [sensor_msgs/BatteryState], `magnetic_field`, `local_plan`, `cost_cloud`,
  `evaluation`, `marker`, `sensor_state`; no velocity smoother (`cmd_vel` comes straight from Nav2)

### Global TF
`/tf`, `/tf_static` — one tree for the whole fleet:
`map → <robot>_odom` (AMCL, ~10 Hz) → `<robot>_base_footprint` (odometry, 20–30 Hz) → sensors (static).
So `lookup_transform('map', '<robot>_base_footprint')` gives any robot's live pose.

## 6. RMF topics (laptop, global names)

**Best for a dashboard (already aggregated, all robots, uniform units):**
| Topic | Type | Rate | Content |
|---|---|---|---|
| **`/fleet_state_update`** | std_msgs/String (**JSON**) | ~2 Hz per fleet | per robot: `status` ("idle"/"charging"/"working"/…), `battery` 0–1, `location {map,x,y,yaw}`, `task_id`, `issues` |
| **`/task_state_update`** | std_msgs/String (JSON) | on change | task status, phases, assigned robot, progress |
| `/task_log_update`, `/fleet_log_update` | std_msgs/String (JSON) | on change | human-readable logs |
| `/fleet_states` | rmf_fleet_msgs/FleetState | 20 Hz | same as above as ROS msgs; `mode`: 0 idle, 1 charging, 2 moving, 3 paused, 4 waiting, 5 emergency, 6 going home, 7 docking, 8 adapter error |
| `/dispatch_states` | rmf_task_msgs/DispatchStates | on change | which fleet won which task |
| `/task_api_responses` | rmf_task_msgs/ApiResponse | per request | reply to every task request (accepted / error) |
| `/nav_graphs` | rmf_building_map_msgs/Graph | latched | waypoints + lanes (to draw the graph) |
| `/rmf_traffic/negotiation_states` | rmf_traffic_msgs/NegotiationStates | on change | traffic conflicts being negotiated |
| `/lane_states`, `/dock_summary`, `/charging_assignments` | rmf_fleet_msgs | | lane closures, docks, chargers |
| `/rmf_fleet_heartbeat` | std_msgs/Header | 2 Hz per fleet | adapters alive (frame_id = fleet) |

Example `/fleet_state_update` payload (live):
```json
{"type":"fleet_state_update","data":{"name":"hiwonder_fleet","robots":{"hiwonder1":{
  "name":"hiwonder1","status":"charging","task_id":"","battery":0.788,
  "location":{"map":"L1","x":-0.50,"y":4.59,"yaw":0.097},"issues":[],
  "unix_millis_time":1790972473213}}}}
```

**Input:** `/task_api_requests` [rmf_task_msgs/ApiRequest] — where tasks are submitted (see §7).
Internals (no need to read): `/rmf_task/bid_*`, `/rmf_task/dispatch_*`, `/rmf_traffic/*` (itineraries,
blockades, negotiation messages, mirror queries).

### How a dashboard gets the data
* **Same laptop or any PC on the Fleet Wi-Fi**: install ROS 2 Humble + **rmw_zenoh built from the same
  `humble` branch (Zenoh 1.8.0 — versions must match)**, use the `zenoh0` environment above (client of
  `tcp/192.168.0.140:7447`, domain 0), then subscribe with rclpy/rclcpp like any ROS topic.
  Use QoS **RELIABLE + TRANSIENT_LOCAL** for `amcl_pose`, `map`, `nav_graphs`; sensor-data QoS for `scan`/`odom`.
* **Web dashboard (browser)**: run `rosbridge_server` (`ros2 launch rosbridge_server rosbridge_websocket_launch.xml`)
  **in the zenoh0 environment** on the laptop, then use roslibjs/websocket on `ws://192.168.0.140:9090`.
* Prefer `/fleet_state_update` + `/task_state_update` (JSON) for robot cards and task lists, and
  `/tf` (`map → <robot>_base_footprint`) or `fleet_state_update.location` for live positions.
  `fleet_state_update` battery is already normalised 0–1 for every robot type.

## 7. Tasks — `~/ros2_fleet/wms_v2.py`

1. Creates a ROS node `wms_task_generator` and a publisher on **`/task_api_requests`**
   (`rmf_task_msgs/ApiRequest`, QoS RELIABLE + TRANSIENT_LOCAL so the dispatcher can't miss it).
2. For each entry builds a JSON **patrol** request and publishes it with a unique `request_id`
   (`wms_taskN_<8 hex>`):
   ```json
   {"type":"dispatch_task_request",
    "request":{"category":"patrol","description":{"places":["3"],"rounds":1},"requester":"wms"}}
   ```
   A patrol with one place = "go to that waypoint". It names **no robot** — RMF chooses.
3. **`rmf_task_dispatcher`** receives each request and runs an auction: it sends a **bid notice** to every
   fleet adapter, each adapter returns its cost (when its robots could finish, given their queues,
   battery and positions), the cheapest fleet wins → `/dispatch_states`, `/task_api_responses`.
4. The winning **fleet adapter** queues the task on one robot, plans it on the nav graph, reserves the
   lanes in the traffic schedule (negotiating with other robots), and drives it **leg by leg**: for each
   leg it sends a Nav2 `navigate_to_pose` goal to `/<robot>/navigate_to_pose`, waits for success, then
   grants the next leg. Progress appears in `/task_state_update`, positions in `/fleet_state_update`.
5. When the queue is empty each robot runs its finishing task: **back to its charger dock**.

The script sends 17 one-place patrols (waypoints 3, 5, 30, 15, 12, 35, 33, 21, 16, 22, 13, 12, 28, 27,
17, SLOWPOK, PIKACHU) and exits; everything after that is RMF. For the dashboard: show
`/task_api_responses` (accepted / rejected), then follow each `task_id` in `/task_state_update`.

> ⚠ Waypoint **"33" does not exist in the current nav graph** (renumbered 2026-10-02), so `task7` is
> rejected by the dispatcher. The final log line still says "All 3 tasks sent" although 17 are sent.

## 8. Quick start (whole system)
```
cd ~/Desktop && ./Fleet_Zenoh.sh start            # routers + all robots + Nav2 + watchdogs
zenoh0                                             # every laptop terminal below
ros2 run rmf_traffic_ros2 rmf_traffic_schedule
ros2 run rmf_task_ros2 rmf_task_dispatcher
cd ~/ros2_fleet && source install/setup.bash
ros2 run limo1_fleet_adapter      fleet_adapter -c src/limo1_fleet/config/limo1_fleet_config.yaml           -n src/limo1_fleet/nav_graph/0.yaml
ros2 run limo2_fleet_adapter      fleet_adapter -c src/limo2_fleet/config/limo2_fleet_config.yaml           -n src/limo2_fleet/nav_graph/0.yaml
ros2 run hiwonder1_fleet_adapter  fleet_adapter -c src/hiwonder1_fleet/config/hiwonder1_fleet_config.yaml   -n src/hiwonder1_fleet/nav_graph/0.yaml
ros2 run hiwonder2_fleet_adapter  fleet_adapter -c src/hiwonder2_fleet/config/hiwonder2_fleet_config.yaml   -n src/hiwonder2_fleet/nav_graph/0.yaml
ros2 run turtlebot1_fleet_adapter fleet_adapter -c src/turtlebot1_fleet/config/turtlebot1_fleet_config.yaml -n src/turtlebot1_fleet/nav_graph/0.yaml
python3 ~/ros2_fleet/wms_v2.py                     # submit tasks
```
