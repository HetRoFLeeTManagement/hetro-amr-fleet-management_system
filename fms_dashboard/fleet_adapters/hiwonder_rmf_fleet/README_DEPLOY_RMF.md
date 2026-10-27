# Limo Pro x2 — Open-RMF Physical Deployment (Humble-in-Docker everywhere)

Each Orin runs ONE Humble container (driver + LiDAR + namespaced Nav2 +
RMF watchdog) on its untouched Ubuntu 20.04 host. The workstation runs RMF
core + the EasyFullControl fleet adapter in Humble containers. Single
distro end-to-end; CycloneDDS; `ROS_DOMAIN_ID=42`.

## What changed in this revision (review corrections)
| # | Fix | Source of truth |
|---|-----|-----------------|
| 1 | `charging_current` 5.0 -> **2.0 A** | Manual 2.1.2: OEM charger is 12.6 V 2 A |
| 2 | `mass` 4.2 -> **4.8 kg** | Manual 1.3: dead load 4.8 kg |
| 3 | `recharge_soc` 1.0 -> **0.9** | Verified eternal-charging-wait at 1.0; 0.9 also skips OEM trickle tail |
| 4 | EFC merge keys `max_merge_waypoint_distance: 0.15` / `max_merge_lane_distance: 0.5` added | Merge-stall replan storm (Nav2 SUCCEEDED vs RMF tracker mismatch) |
| 5 | LiDAR launch now selectable **tg30 (default) / tmini** | limo_1 carries the retrofitted YDLIDAR TG30 (512000 baud, 30 m, 20 kHz, 8 Hz); stock units ship T-mini Pro |
| 6 | Nav2: `movement_time_allowance` 15 -> **60 s**, goal tol xy **0.10** / yaw **0.15**, `observation_persistence: 1.0` added | Traffic-hold Status-6 aborts; merge-stall; ghost-robot costmap dropout |
| 7 | `stop()` clears execution only if `identifier.is_same(activity)` | Late stop for a superseded activity must not kill the new leg |
| 8 | Dispatch script enforces **8 s stagger** | Simultaneous 3-task dispatch provoked negotiation forfeit storms |


## v3 (final) — changes on top of the v2 review
| # | Change | Why (verified source) |
|---|--------|-----------------------|
| 9 | RobotClientAPI command core race-hardened: per-robot `_cmd_id` tags every navigate/stop; stale callbacks ignored; completion set ONLY on `STATUS_SUCCEEDED`; distance gate `GATE_M=0.30` | The v2 API still marked complete on ANY terminal status — the exact stale-cancel race that produced the 50 ms phantom-leg cascade in the sim fleet (error1.txt). Ported from the final working sim API. |
| 10 | Tolerance stack made explicit and enforced: Nav2 xy `0.10` < RMF merge `0.15` < API gate `0.30` | Merge-stall replan storm (robot 0.309 m short of waypoint, Nav2 SUCCEEDED, RMF replanned every ~90 ms). Reordering any pair deadlocks. |
| 11 | fleet_adapter probes FleetConfiguration for merge setters at startup and LOGS the outcome | `max_merge_waypoint_distance` verified absent as a python attribute in rmf 2.12; YAML key parsing is build-dependent. The log line removes the guesswork. |
| 12 | `scripts/preflight.py` = commissioning GATE 0 | Real-AMR rule: nothing moves until nav server + fresh AMCL + fresh BMS + SoC and clock sync all PASS. |
| 13 | Dispatch stagger 8 s -> **20 s** default, `--stagger N` flag | 8 s was a sim value under RTF 0.18 (~1.4 sim-s). Real robots run wall-clock; 20 s ≈ leading Limo clearing a 5 m shared exit at 0.25 m/s. |

Commissioning order (unchanged 5 gates, now with GATE 0):
`preflight.py` -> wheels-off -> dead-man drill (kill adapter mid-goal, watchdog halts) -> floor solo per robot -> forced two-robot conflict at the shared exit -> full rotation.

## Phase 0 — prerequisites
* Robot hosts (one-time): `sudo apt install docker.io docker-compose-v2`
  then `sudo usermod -aG docker agilex` (re-login).
* Copy your map into `robot_side/maps/warehouse_tg30.yaml` + `.pgm`
  (edit `image:` inside the yaml to the bare filename).
* Copy the matching nav2 params: `config/nav2_params_limo_N_humble.yaml`
  -> `robot_side/nav2_params.yaml` (per robot).
* Both robots + workstation on the same 5 GHz SSID; nothing else on
  domain 42. Battery charged; robot ELEVATED for every first-run test.

## Phase 1 — robot containers
    scp -r robot_side agilex@<limo1_ip>:~/limo_rmf/
    ssh agilex@<limo1_ip>
    cd ~/limo_rmf && NS=limo_1 LIDAR=tg30 docker compose \
        -f docker/docker-compose.yaml up -d --build     # ~15-25 min on Orin
    docker logs -f limo_rmf
Robot 2: `NS=limo_2 LIDAR=tmini` (or `tg30` if it is also retrofitted).
Tip: build once, then
`docker save <image> | ssh agilex@<limo2> docker load`.

Verify isolation from the workstation:
    docker run --rm --net host -e ROS_DOMAIN_ID=42 \
      -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ros:humble \
      bash -c "apt-get update -qq && apt-get install -yq \
      ros-humble-rmw-cyclonedds-cpp >/dev/null; ros2 topic list" | grep limo_
Only namespaced topics must appear. Localize each robot (RViz 2D Pose
Estimate on `/limo_N/initialpose`).

## Phase 2 — nav graph
Follow `nav_graph/GRAPH_GUIDE.md` -> `nav_graph/0.yaml`, then:
    python3 scripts/validate_graph.py nav_graph/0.yaml
Zero dead-ends, all names reachable from both chargers — or do not proceed.

## Phase 3 — workstation RMF
    docker compose -f docker/docker-compose.yaml up -d --build
    docker compose -f docker/docker-compose.yaml logs -f fleet-adapter
Adapter registers each robot only after a REAL pose + REAL BMS reading.

Before first run, confirm the EFC merge-key names against your build:
    grep -n "merge" <rmf_ws>/src/rmf/rmf_ros2/rmf_fleet_adapter/src/rmf_fleet_adapter/agv/EasyFullControl.cpp
If your build uses different YAML keys, rename them in
`config/limo_fleet_config.yaml` accordingly.

## Phase 4 — commissioning gates (in order, no skipping)
1. **Wheels-off adapter drill** (robot 1 elevated):
       python3 scripts/dispatch_tasks.py <wp_a> <wp_b>
   Wheels respond; watch `/limo_1/limo_status` voltage.
2. **Dead-man drill** — still elevated, mid-task:
       docker compose -f docker/docker-compose.yaml stop fleet-adapter
   Robot HALTS within ~3 s (watchdog cancels the Nav2 goal). Restart.
3. Floor, single robot: same patrol at 0.25 m/s; RMF ETA ~= reality.
4. **Forced-conflict drill**, both robots:
       python3 scripts/dispatch_tasks.py --demo
   One robot yields at a holding point, then proceeds. No e-stops = pass.
5. Real task rotation. Log one full discharge; refine `V_EMPTY`/`V_FULL`
   in `RobotClientAPI.py` from the curve.

## Scale to 5 robots
Add limo_3..5 blocks in the fleet config + chargers/holding points in the
graph + one robot container each. Nothing else changes.

## Quick troubleshooting
* "Waiting for initial pose AND BMS": robot not localized or limo_status
  missing -> `docker logs limo_rmf` on the robot.
* Robot ignores dispatch: `navigate_to_pose` must exist under `/limo_N`.
* Constant replans on straight lanes: goal tolerance vs merge distance —
  Nav2 xy tol (0.10) must stay BELOW `max_merge_waypoint_distance` (0.15).
* Task rejected "cannot be found in navigation graph": name typo — check
  the NAMED list from `validate_graph.py`.
