# Open-RMF fleet adapters (one per AMR fleet)

Copies of the ROS 2 fleet adapter packages from `~/ros2_fleet/src` on the hub laptop — the RMF side of every fleet.
The dashboard starts these adapters (see the main [README](../README.md) §4); this folder versions their code
and configuration.

| Folder | RMF fleet | Robots | Battery source (→ SoC) |
|---|---|---|---|
| `limo_rmf_fleet/` | `limo_fleet` | **old combined Limo fleet — fallback only, never run with limo1/limo2 below** · shared nav graph | `/limo1/status`, `/limo2_status` (LimoStatus V, 9.9–12.6) |
| `limo1_fleet/` | `limo1_fleet` | limo1 (since 2026-10-07; patrol only) | `/limo1/status` (LimoStatus V) |
| `limo2_fleet/` | `limo2_fleet` | limo2 (since 2026-10-07; patrol + **delivery**, ESP32 screw jack — see [`docs/LIMO2_JACK_DELIVERY.md`](../docs/LIMO2_JACK_DELIVERY.md)) | `/limo2_status` (LimoStatus V) |
| `hiwonder_rmf_fleet/` | `hiwonder_fleet` | hiwonder1, hiwonder2 (MentorPi, mecanum) | `/hiwonderN/battery_status` (UInt16 mV, 6.9–8.4) |
| `turtlebot_rmf_fleet/` | `turtlebot_fleet` | turtlebot1 (TurtleBot3 burger) | `/turtlebot1/battery_state` (V, 11.0–12.6) |

## Inside each package

| Path | What it is |
|---|---|
| `<fleet>_fleet_adapter/<fleet>_fleet_adapter/fleet_adapter.py` | EasyFullControl adapter: loads the config + nav graph, registers the robots that are up (waits ≤ 60 s each, skips missing ones), relays navigate/stop/actions, publishes the `/rmf_fleet_heartbeat` the robot watchdogs listen to |
| `<fleet>_fleet_adapter/<fleet>_fleet_adapter/RobotClientAPI.py` | Bridge to each robot's Nav2: pose from TF `map → base_frame` (fallback `amcl_pose`, covariance gate), battery read-through, `navigate_to_pose` goals with per-command ids, re-send of aborted goals (R1), completion only on SUCCEEDED and inside the gate distance |
| `config/<fleet>_fleet_config.yaml` | RMF fleet config: speed/acceleration limits, footprint/vicinity, battery system, `finishing_request: charge`, robot list with chargers and topics (`robot_ros_topics`, `base_frame`). The `fleet_manager` block is an RMF template placeholder (unused). |
| `nav_graph/0.yaml` | the shared nav graph (76 waypoints, 131 lanes), identical in all three |
| `robot_side/` | files that run on the robots: `rmf_watchdog.py` (halt on lost heartbeat), Nav2 params/launch, Docker files, tuning |
| `scripts/` | helpers (`dispatch_tasks.py`, `validate_graph.py`, `preflight.py`) |
| `run.py` | site.json → building.yaml step of the nav-graph generation |
| `README_DEPLOY_RMF.md` | original deployment notes (parts describe the older CycloneDDS setup; the fleet now runs on rmw_zenoh — see `docs/fleet/`) |
| `*.bak_<reason>_<date>` | dated backups kept from tuning sessions (the project's convention) |

## Build and run (on the hub laptop)

```bash
cd ~/ros2_fleet
colcon build --packages-select limo_fleet_adapter hiwonder_fleet_adapter turtlebot_fleet_adapter   # no --symlink-install
zenoh0
ros2 run limo_fleet_adapter fleet_adapter \
  -c src/limo_rmf_fleet/config/limo_fleet_config.yaml -n src/limo_rmf_fleet/nav_graph/0.yaml
# hiwonder_fleet_adapter / turtlebot_fleet_adapter: same with their config and nav_graph
```

The live copies used by the fleet stay in `~/ros2_fleet/src`; after changing them, copy them here again
(`rsync -a --exclude __pycache__ ~/ros2_fleet/src/<fleet>_rmf_fleet fleet_adapters/`) and commit.
