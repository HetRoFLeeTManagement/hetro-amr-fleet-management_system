# Starting the fleet + FMS, and where the dashboard gets its data

_For whoever is wiring the dashboard (`~/hetro-amr-fleet-management_system`) to the live system.
Verified on the hub laptop `pop-os` (192.168.0.140), 2026-10-04. More background:
`~/Desktop/FLEET_README.md` (every robot topic) and `~/Desktop/FLEET_KNOWLEDGE_BASE.md` (full history)._

---

## 1. How Zenoh works here (30-second version)

* All machines use ROS 2 Humble with **rmw_zenoh** — no DDS. Every ROS process must have
  `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and `ROS_DOMAIN_ID=0`, or it sees nothing.
* **The laptop runs the hub Zenoh router** on `tcp/192.168.0.140:7447`.
* **Each robot runs its own Zenoh router**, which connects to the laptop router. Robot nodes talk only to
  their local router.
* **Anything on the laptop** (RMF, RViz, ros2 CLI, rosbridge, scripts) joins as a **client of the laptop
  router** — that is what the `zenoh0` alias sets up.

So the order is always: **laptop router → robots → (in `zenoh0` terminals) RMF → dashboard bridge**.

---

## 2. The `zenoh0` alias (run it in EVERY laptop terminal first)

Defined in `~/.bashrc` (line ~163):
```bash
alias zenoh0='source /opt/ros/humble/setup.bash && source ~/ros2_fleet/install/setup.bash \
  && export RMW_IMPLEMENTATION=rmw_zenoh_cpp \
  && export ZENOH_CONFIG_OVERRIDE='\''mode="client";connect/endpoints=["tcp/192.168.0.140:7447"]'\'' \
  && export ROS_DOMAIN_ID=0 && echo "Zenoh client environment loaded! Connected to laptop router."'
```
What it does: sources ROS 2 + the RMF workspace (`~/ros2_fleet`), selects rmw_zenoh, and makes this
terminal's nodes **clients of the laptop router**.

```bash
zenoh0
ros2 daemon stop          # once per session — otherwise `ros2 topic list` can show stale results
ros2 topic list           # should show /limo1/..., /hiwonder1/..., /rmf_..., /fleet_states, ...
```
⚠ Do **not** run `zenoh0` in the terminal that starts the laptop router — the router must not be a client
of itself (`Fleet_Zenoh.sh` / `robust_zenohd.sh` handle this).

---

## 3. Start the robots — `Fleet_Zenoh.sh` (normal terminal, no `zenoh0` needed)

```bash
cd ~/Desktop
./Fleet_Zenoh.sh start                          # laptop router + all 5 robots
./Fleet_Zenoh.sh start --robots limo1,hiwonder1 # only some robots
./Fleet_Zenoh.sh status                         # nav ACTIVE? watchdog running? link drops?
./Fleet_Zenoh.sh stop                           # stop robot stacks (laptop router stays up)
./Fleet_Zenoh.sh router-stop                    # also stop the laptop router
```
What `start` does:
1. Starts the **laptop router** (`~/Desktop/robust_zenohd.sh`, auto-restarts, log `~/robust_zenohd.log`)
   if it isn't already listening on :7447.
2. For each robot in parallel, over SSH: checks its clock (NTP to the laptop), starts its Docker container if
   needed, then starts **its own Zenoh router → hardware bringup → Nav2 → RMF watchdog**, and prints
   `RESULT: OK` / `FAIL`.

Robots: `limo1`, `limo2`, `hiwonder1`, `hiwonder2`, `turtlebot1`. Each is its own RMF fleet
(`<robot>_fleet`) with its own adapter. Robots must be parked on their docks before starting (Nav2 starts localized there).

---

## 4. Start the FMS (Open-RMF) — each in its own terminal, in this order

Same commands as `~/Desktop/cmds_fleet`. **Every terminal: `zenoh0` first.**

```bash
# T1 — traffic schedule (central traffic database; start first)
zenoh0
ros2 run rmf_traffic_ros2 rmf_traffic_schedule

# T2 — task dispatcher (runs the task auctions)
zenoh0
ros2 run rmf_task_ros2 rmf_task_dispatcher

# T3..T7 — one fleet adapter per robot (start only the robots you use)
zenoh0 && cd ~/ros2_fleet && source install/setup.bash
ros2 run limo1_fleet_adapter fleet_adapter \
  -c ~/ros2_fleet/src/limo1_fleet/config/limo1_fleet_config.yaml \
  -n ~/ros2_fleet/src/limo1_fleet/nav_graph/0.yaml

zenoh0 && cd ~/ros2_fleet && source install/setup.bash
ros2 run limo2_fleet_adapter fleet_adapter \
  -c ~/ros2_fleet/src/limo2_fleet/config/limo2_fleet_config.yaml \
  -n ~/ros2_fleet/src/limo2_fleet/nav_graph/0.yaml

zenoh0 && cd ~/ros2_fleet && source install/setup.bash
ros2 run hiwonder1_fleet_adapter fleet_adapter \
  -c ~/ros2_fleet/src/hiwonder1_fleet/config/hiwonder1_fleet_config.yaml \
  -n ~/ros2_fleet/src/hiwonder1_fleet/nav_graph/0.yaml

zenoh0 && cd ~/ros2_fleet && source install/setup.bash
ros2 run hiwonder2_fleet_adapter fleet_adapter \
  -c ~/ros2_fleet/src/hiwonder2_fleet/config/hiwonder2_fleet_config.yaml \
  -n ~/ros2_fleet/src/hiwonder2_fleet/nav_graph/0.yaml

zenoh0 && cd ~/ros2_fleet && source install/setup.bash
ros2 run turtlebot1_fleet_adapter fleet_adapter \
  -c ~/ros2_fleet/src/turtlebot1_fleet/config/turtlebot1_fleet_config.yaml \
  -n ~/ros2_fleet/src/turtlebot1_fleet/nav_graph/0.yaml

# optional — publishes the nav graph markers for RViz
zenoh0
ros2 run rmf_visualization_navgraphs navgraph_visualizer_node
```
An adapter logs `Registered N/N robots` when its robots are up and localized (it waits ≤60 s per robot,
then skips a missing one). Start the adapters **after** `Fleet_Zenoh.sh start` has finished.

**Submitting tasks** (what the dashboard will also do): `zenoh0 && python3 ~/ros2_fleet/wms_v2.py`
publishes patrol requests on `/task_api_requests`.

---

## 5. Getting the data into the dashboard (browser)

A browser cannot speak Zenoh → run **rosbridge** on the laptop, **inside a `zenoh0` terminal**:
```bash
sudo apt install ros-humble-rosbridge-server      # once — NOT installed yet (2026-10-04)
zenoh0
ros2 launch rosbridge_server rosbridge_websocket_launch.xml     # → ws://192.168.0.140:9090
```
Without `zenoh0` rosbridge would use the wrong middleware and see no topics.
QoS: subscribe to latched topics (`/nav_graphs`, `/<robot>/map`, `/<robot>/amcl_pose`) with
`durability: transient_local`.

---

## 6. RMF topics you can subscribe to (live list from this system)

### Robot / fleet state — main dashboard feed
| Topic | Type | Published by | Content |
|---|---|---|---|
| **`/fleet_state_update`** | std_msgs/String (JSON) | each fleet adapter, ~2 Hz | per robot: `status`, `battery` 0–1, `location {map,x,y,yaw}`, `task_id`, `issues` |
| `/fleet_states` | rmf_fleet_msgs/FleetState | each adapter, 20 Hz | same as msgs; `mode` 0 idle, 1 charging, 2 moving, 3 paused, 4 waiting, 5 emergency, 6 going home, 7 docking, 8 adapter error; `path` = planned waypoints |
| `/fleet_log_update` | std_msgs/String (JSON) | adapters | robot log lines |
| `/rmf_fleet_heartbeat` | std_msgs/Header | each adapter, 2 Hz | `frame_id` = fleet name → "adapter alive" |
| `/dock_summary`, `/charging_assignments`, `/lane_states` | rmf_fleet_msgs | adapters | docks, charger assignment, closed lanes |

### Tasks — lifecycle, dispatcher and **bidding**
| Topic | Type | Direction | Content |
|---|---|---|---|
| **`/task_api_requests`** | rmf_task_msgs/ApiRequest | dashboard → RMF | submit / cancel tasks (JSON in `json_msg`; RELIABLE + TRANSIENT_LOCAL) |
| `/task_api_responses` | rmf_task_msgs/ApiResponse | RMF → dashboard | accepted / rejected per `request_id` |
| **`/task_state_update`** | std_msgs/String (JSON) | adapters | task status, phases, assigned robot, progress |
| `/task_log_update` | std_msgs/String (JSON) | adapters | task log lines |
| **`/rmf_task/bid_notice`** | rmf_task_msgs/BidNotice | dispatcher → adapters | a new auction opened (task id + request) |
| **`/rmf_task/bid_response`** | rmf_task_msgs/BidResponse | adapters → dispatcher | each fleet's proposal (robot, finish time, cost) |
| **`/dispatch_states`** | rmf_task_msgs/DispatchStates | dispatcher | auction result: which fleet won which task |
| `/rmf_task/dispatch_request` | rmf_task_msgs/DispatchCommand | dispatcher → winning adapter | "you got the task" |
| `/rmf_task/dispatch_ack` | rmf_task_msgs/DispatchAck | adapter → dispatcher | acknowledgement |

### Traffic schedule & negotiation (the "scheduler")
| Topic | Type | Content |
|---|---|---|
| `/rmf_traffic/participants` | rmf_traffic_msgs/Participants | every robot registered in the schedule (id, name, owner fleet, footprint) |
| `/rmf_traffic/negotiation_states` | rmf_traffic_msgs/NegotiationStates | traffic conflicts currently being negotiated (good "conflict" indicator) |
| `/rmf_traffic/negotiation_statuses` | rmf_traffic_msgs/NegotiationStatuses | status of ongoing negotiations |
| `/rmf_traffic/negotiation_notice` / `_proposal` / `_conclusion` / `_forfeit` / `_refusal` / `_rejection` / `_ack` / `_repeat` | rmf_traffic_msgs/Negotiation* | negotiation protocol messages |
| `/rmf_traffic/itinerary_set` / `_extend` / `_delay` / `_clear` / `_reached` | rmf_traffic_msgs/Itinerary* | robots' planned trajectories sent to the schedule |
| `/rmf_traffic/heartbeat` | rmf_traffic_msgs/Heartbeat | schedule node alive |
| `/rmf_traffic/schedule_startup`, `/rmf_traffic/registered_queries`, `/rmf_traffic/query_update_1`, `/rmf_traffic/schedule_inconsistency`, `/rmf_traffic/blockade_*` | rmf_traffic_msgs | schedule internals / mirrors |
| `/trajectories` | visualization_msgs/MarkerArray | trajectories for RViz (if the visualizer runs) |

### Site / map
| Topic | Type | Content |
|---|---|---|
| `/nav_graphs` | rmf_building_map_msgs/Graph (latched) | 76 waypoints + lanes of the RMF nav graph |
| `/<robot>/map` | nav_msgs/OccupancyGrid (latched) | site map (same on every robot) |
| `/tf` | tf2_msgs/TFMessage | `map → <robot>_odom → <robot>_base_footprint` (limo1: `limo1_base_link`) |

Per-robot topics (`/<robot>/scan`, `odom`, `amcl_pose`, `plan`, `cmd_vel`, battery, …) are listed in
`FLEET_README.md` §5. Battery: prefer `/fleet_state_update` (already 0–1 for every robot type).

**Check anything yourself:**
```bash
zenoh0
ros2 topic list -t | grep -E 'rmf|fleet|task|dispatch'
ros2 topic echo /fleet_state_update --once
ros2 topic echo /rmf_task/bid_notice          # then submit a task to see an auction
ros2 interface show rmf_task_msgs/msg/BidResponse
```
Bid/dispatch/negotiation topics are **event-driven**: they only carry messages while tasks are being
auctioned or robots negotiate, so `echo` will be silent until you submit a task.

---

## 7. Quick checklist when "the dashboard shows nothing"

1. `ss -ltn | grep 7447` → laptop router listening? (else `./Fleet_Zenoh.sh start`)
2. `./Fleet_Zenoh.sh status` → robots `nav: ACTIVE`?
3. Are T1–T5 running and adapters printed `Registered N/N robots`?
4. Was rosbridge started **in a `zenoh0` terminal**? Is `ws://192.168.0.140:9090` reachable?
5. `zenoh0; ros2 daemon stop; ros2 topic echo /fleet_state_update --once` → data on the ROS side?
