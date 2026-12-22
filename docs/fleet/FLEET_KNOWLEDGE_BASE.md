# Fleet Knowledge Base — ROS 2 AMR fleet on rmw_zenoh + Open-RMF

_Written 2026-10-03 as a hand-over for another engineer / AI session. It explains what the system is,
how every piece was built, **why** each decision was made (including the dead ends), the current state,
and what is still open. Companion file: `~/Desktop/FLEET_README.md` (short "how it is wired" guide with the
full topic lists for the dashboard)._

---

## 0. TL;DR

* 5 AMRs (2 AgileX Limo Pro, 2 Hiwonder MentorPi, 1 TurtleBot3 burger) + 1 laptop, all ROS 2 **Humble**,
  middleware **rmw_zenoh** (source-built, Zenoh 1.8.0) — **no DDS**.
* **Each robot runs its own Zenoh router**; robot nodes stay local; each robot router has one TCP link to the
  **laptop router** `tcp/192.168.0.140:7447`. Open-RMF (traffic schedule, dispatcher, 3 fleet adapters) runs
  on the laptop.
* Everything is launched with **`~/Desktop/Fleet_Zenoh.sh start`** (laptop router + every robot: router →
  drivers → Nav2 → RMF watchdog) and stopped with `./Fleet_Zenoh.sh stop`.
* Nav2 is **1.1.20** everywhere (source-built on the Limos, apt on Hiwonders/TurtleBot).
* Biggest lessons: per-host routers (not one central router), clock sync, Wi-Fi power-save off,
  `bt_navigator.default_server_timeout 1000`, router link-block cap 1 s, never trust a "RESULT: OK" without
  checking TF/localization.

---

## 1. Hardware & access

| Robot | Platform | IP | SSH user | Where ROS runs | Workspace | Zenoh workspace |
|---|---|---|---|---|---|---|
| limo1 | AgileX Limo Pro, Jetson (host Ubuntu 20.04) | 192.168.0.179 | `agilex` | Docker `limo1_humble` (22.04/Humble) | `/workspace` | `/root/ws_rmw_zenoh` |
| limo2 | AgileX Limo Pro, Jetson JP6 (Ubuntu 22.04) | 192.168.0.141 | `agilex` | **bare metal** | `~/agilex_ws` | `~/ws_rmw_zenoh` |
| hiwonder1 | Hiwonder MentorPi, Pi 5 (host 24.04) | 192.168.0.106 | `hiwonder1` | Docker `hiwonder_1` | `/home/ros2_hiwonder` | `/root/ws_rmw_zenoh` |
| hiwonder2 | MentorPi mecanum, Pi 5 | 192.168.0.197 | `hiwonder1` (same) | Docker `hiwonder_1` | `/home/ros2_hiwonder` | `/root/ws_rmw_zenoh` |
| turtlebot1 | TurtleBot3 burger, Pi 5 (host 24.04), OpenCR, LDS-02 | 192.168.0.246 | `rohith` | Docker `turtlebot3_core` (Humble) | `/root/turtlebot3_ws` | `/root/ws_rmw_zenoh` |
| laptop | `pop-os` | 192.168.0.140 | `spidey` | native | `~/ros2_fleet` (RMF + adapters) | `~/ws_rmw_zenoh` |

* Robot passwords: `~/.limo_fleet_credentials` (loaded by `fleet_common.sh`). IPs: `~/.limo_ips`; robots are
  identified by **MAC** in `fleet_common.sh` (IPs are DHCP). Old docs that say limo2 = .140 are wrong
  (.140 is the laptop).
* **Always reuse the existing named containers** (`docker start` + `docker exec`), never `docker run` new
  ones — their state lives in the container's writable layer. limo1's container was backed up with
  `docker export` → `~/Desktop/limo1/limo1_humble_export_final.tar.gz` and re-created from
  `limo1_humble:restored` (`--network host --privileged -v /dev:/dev`, tegra + cuda mounts, `-w /workspace`).
* Network: Wi-Fi SSID "Fleet", 192.168.0.0/24. All robots have Wi-Fi power-save **off**
  (`/etc/NetworkManager/conf.d/99-wifi-powersave-off.conf` + `nmcli con mod <conn> 802-11-wireless.powersave 2`).

---

## 2. History — how we got here (and the dead ends)

1. **Start:** fleet ran on CycloneDDS (multicast), then a zenoh-bridge, then "full rmw_zenoh" with **every robot
   node as a client of the single laptop router**. Symptoms on Zenoh: random `Failed to change state for node X`
   at Nav2 startup (different node each time), `async_send_request failed`, Limos rotating backwards and stopping,
   `bond TypeHashNotSupported`, `bad_alloc` crashes.
2. **Misdiagnoses (do not repeat):** Zenoh discovery race; the 1 s `nav2_util` service timeout (patched to 10 s
   in `service_client.hpp` lines 66/102 — didn't fix it, patch still present); "router instability"; and the
   wrong advice that hub-and-spoke (one central router) is fine.
3. **Real causes found:**
   * **Topology.** With every node a client of the laptop router, even `lifecycle_manager ↔ amcl` on the
     *same robot* went over Wi-Fi. The router closes a transport after it blocks for
     `block.wait_before_close` (5 s default) → in-flight service calls dropped → random lifecycle failures.
     **Fix: per-host routers** (official rmw_zenoh topology). Verified on limo1: 7/7 cold starts (old: ~1/5),
     laptop-router kill didn't disturb navigation, auto-reconnect in seconds, 13-min and 28-min soaks clean.
   * **Clock drift.** Zenoh HLC re-stamps data >500 ms "in the future" and logs an error **per message**; the
     log storm itself caused heartbeat timeouts. Robots (esp. Hiwonders: one 44 h behind, one 22 days) had no
     time sync. **Fix:** laptop `chrony` serves NTP (`/etc/chrony/chrony.conf`: `allow 192.168.0.0/24`,
     `local stratum 10`), every robot `systemd-timesyncd` `NTP=192.168.0.140`. Offsets now ~±1–15 ms.
   * **Old Nav2.** Limos had Nav2 1.1.14 (source) → `bond TypeHashNotSupported` under Zenoh. **Fix:** source
     build of the `humble` branch = **1.1.20**.
   * **Orphaned processes.** An early stop script missed Nav2 process names → 128 orphans → `bad_alloc`.
     **Fix:** `robot_zenoh.sh` kills by a full process-name list and verifies none survive.
   * **Wi-Fi power save** caused link stalls → turned off on all robots.
4. **Peer-mode deadlock (limo2):** with robot nodes in Zenoh *peer* mode, limo2's `velocity_smoother` froze at
   startup (gdb: rx threads stuck in `Gossip::link_states` / `Face::send_declare`). **Fix:** robot nodes are
   **clients of the local router** (`mode="client"; connect tcp/localhost:7447; multicast off`).
5. **Fleet halt incident 2026-09-29 15:22:** hiwonder2's Wi-Fi link clogged; the laptop router blocked 5 s on
   each push (> the robots' 3 s RMF watchdog) → **every robot halted**. **Fix:** router
   `transport/link/tx/queue/congestion_control/block/wait_before_close = 1 s` on laptop + robot routers.
6. **Limos stopping mid-task 2026-09-30:** Nav2 BT gave recovery servers only **20 ms** to acknowledge
   (`bt_navigator.default_server_timeout: 20`; limo2's file didn't set it = default 20) → recoveries "failed"
   instantly → goal aborted → adapter waited for RMF to replan (minutes / never). Limos run Nav2 as separate
   processes so ACKs go through the router; Hiwonders run Nav2 composed and never hit it. **Fix:**
   `default_server_timeout: 1000` on all robots + adapter **auto-retry of aborted goals** (R1). Next run:
   115 legs, 0 stalls, 0 manual goals.

---

## 3. Zenoh architecture (current)

```
robot: drivers + Nav2 + watchdog ──(client, localhost)──► robot rmw_zenohd :7447 ──TCP──► laptop rmw_zenohd :7447
laptop: RViz, RMF schedule/dispatcher, 3 fleet adapters, wms, dashboard ──(client)──► laptop rmw_zenohd
```
* rmw_zenoh: `github.com/ros2/rmw_zenoh` branch `humble`. Robots at commit **944378f**, laptop at tag 0.1.10;
  both **Zenoh 1.8.0** (compatible). Built with colcon Release; on Pis/Jetsons use
  `CARGO_BUILD_JOBS=2 MAKEFLAGS=-j2 --parallel-workers 1` (OOM kills otherwise). TurtleBot build ≈31 min.
* **Laptop router** `~/Desktop/robust_zenohd.sh`: auto-restart loop around `ros2 run rmw_zenoh_cpp rmw_zenohd`,
  `unset ZENOH_CONFIG_OVERRIDE` (a leaked `zenoh0` override made the router try to be a client of itself →
  "Error opening Session"), `ZENOH_CONFIG_OVERRIDE=...block/wait_before_close=1000000`,
  `RUST_LOG=info,zenoh::net::routing::dispatcher::pubsub=off` (a `RUST_LOG` without the `info,` base level hid
  real errors). Log `~/robust_zenohd.log`. **Only one process may own port 7447** — a hand-started router makes
  the loop fail every 2 s ("Address already in use").
* **Robot router** (from `robot_zenoh.sh`):
  `listen tcp/0.0.0.0:7447; connect tcp/192.168.0.140:7447; block/wait_before_close=1000000`.
* **Robot nodes**: `mode="client"; connect tcp/localhost:7447; scouting/multicast/enabled=false`,
  `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, `ROS_DOMAIN_ID=0`.
* **Laptop tools**: alias `zenoh0` (client of `tcp/192.168.0.140:7447`, domain 0); run `ros2 daemon stop` once
  after switching RMW or the CLI shows stale topics.

---

## 4. Launch system (files on the laptop)

| File | Role |
|---|---|
| `~/Desktop/Fleet_Zenoh.sh` | **Main launcher**: `start / stop / status / router-stop [--robots a,b]`. Per-robot arrays at the top: `ZWS` workspace, `ZZENOH`, `ZWATCHDOG`, `ZFLEET`, `ZEXTRA` env, `ZBRINGUP`/`ZNAV` launch overrides, `ZNAVREADY` (number of "Managed nodes are active" to wait for: 2 for Hiwonders/TurtleBot) |
| `~/Desktop/fleet_zenoh/robot_zenoh.sh` | Robot-side `start/stop/status`, **copied onto each robot on every start** (laptop copy = source of truth). Logs `<ws>/zenoh_logs/{router,hw,nav,watchdog}.log` |
| `~/Desktop/fleet_common.sh` | Inventory: MACs, users, containers, workspaces, launch names, watchdog paths, credentials loader, `rsh` SSH helper, `discover_ip` |
| `~/Desktop/robust_zenohd.sh` | Laptop router with auto-restart |
| `~/Desktop/Monitor_Network.sh` → `fleet_zenoh/fleet_net_monitor.py` | Live network reliability per robot (ping loss/outages, Wi-Fi stats over SSH, `/odom` gaps via Zenoh, router link drops, watchdog LOST). Verdict RELIABLE/DEGRADED/UNRELIABLE/DOWN. Logs `~/ros2_fleet/log/netmon_*` |
| `~/ros2_fleet/tools/rmf_chain_monitor.py` | Times every RMF leg: clearance → Nav2 accept → first cmd_vel → wheels → Nav2 result → leg done → next clearance; also aborts, retries, cov-withheld. Logs `~/ros2_fleet/log/rmf_chain_*` |
| `~/Desktop/scan_match_check.py ROBOT MAP` | "Is the robot localized?" — % of scan beams on map walls (>85 % good). **Use the robot's own map copy** (the laptop's `mapy/.../caarlab_hall_edited.pgm` differs from the robots') |
| `~/Desktop/FLEET_README.md` | Short wiring guide + every topic for the dashboard |
| `~/Desktop/dumps_sh/`, `dumps_md/` | Old scripts/docs + backups (old DDS `Launch_Fleet.sh`, `Stop_Fleet.sh`, old single-router Zenoh launchers, original context `.md` files) |

**`Fleet_Zenoh.sh start` sequence per robot (parallel):** NTP offset check (<400 ms) → `docker start <ctr>`
(no-op if up) + copy `robot_zenoh.sh` → stop any old stack → **router** (wait "Started Zenoh router") →
**bringup** (15 s, check for session errors / died) → **navigation** (wait up to 120 s for N× "Managed nodes are
active") → **RMF watchdog** → `RESULT: OK/FAIL`. `stop` sends SIGINT, waits 10 s, then SIGKILL by PID; ignores
zombie (`<defunct>`) processes (hiwonder2's container never reaps them); a stopped container is reported as
"nothing running".

**Known gap:** a driver that dies *after* the 15 s bringup check (e.g. TurtleBot OpenCR on a flat battery) still
gives `RESULT: OK`. Always verify with `status` + a TF/localization check.

**RMF watchdog** (`rmf_watchdog.py`, same file on every robot, repo copy in
`~/ros2_fleet/src/*_rmf_fleet/robot_side/`): adapters publish `/rmf_fleet_heartbeat` (std_msgs/Header,
`frame_id` = fleet name) at 2 Hz; if a robot's own fleet heartbeat is missing >3 s while armed it cancels the
Nav2 goal and publishes zero `cmd_vel`; "heartbeat RESTORED" releases it. Uses its own receive time (immune to
clock skew).

---

## 5. Per-robot setup details

Common: Nav2 Humble 1.1.20, AMCL, shared map `caarlab_hall_edited` (same file on all robots, md5 `1eba0d…`) +
keepout mask `caarlab_hall_keepout`, **topics `/<robot>/…`**, **frames `<robot>_…`** on one global `/tf`
(`map → <robot>_odom → <robot>_base_footprint/base_link`). Initial poses = RMF docks (§7).

### limo1 (container `limo1_humble`, `/workspace`, copy-install)
* Nav2 1.1.20 source in `src/navigation2`; old 1.1.14 kept as `src/navigation2_old_degraded_1.1.14`
  (`COLCON_IGNORE`). `nav2_util` patch (service timeout 1→10 s) still in the new source. Clutter moved to
  `/workspace/dumps`. Also an older verified build at `/root/ws_nav2_humble` (to be deleted once `/workspace`
  is fully trusted). TEB planner skipped (OOM, unused).
* Launch: `limo_bringup limo_start.launch.py` → `limo1_navigation.launch.py`; params
  `limo_bringup/param/navigation2.yaml` (MPPI, `CostCritic.consider_footprint: false` — required by 1.1.20 when
  only `robot_radius` is set; `goal_checker` xy 0.15; `default_server_timeout 1000`).
* Base frame **`limo1_base_link`**. Battery/status `/limo1/status` (limo_msgs/LimoStatus, V).
* ⚠ **Lidar port hard-coded `/dev/ttyUSB1`** in `limo_bringup/param/ydlidar.yaml`; after a reboot the lidar
  can enumerate as ttyUSB0 → no scan → no `map` TF → nav never active. Stable name `/dev/ydlidar` exists —
  proposed fix: `port: /dev/ydlidar` (not applied yet).
* Copy-install: edit **both** `src/` and `install/` param files (or rebuild).

### limo2 (bare metal, `~/agilex_ws`, symlink-install)
* Same Nav2 1.1.20 swap; needed `sudo apt install libnanoflann-dev` for `nav2_route`; builds with
  `MAKEFLAGS=-j2 --parallel-workers 2 --packages-skip nav2_system_tests teb_local_planner`.
* Launch `limo2_navigation.launch.py` uses **`param/navi.yaml`** (not navigation2.yaml!). `consider_footprint:
  false`, `default_server_timeout 1000` (was unset).
* Base frame `limo2_base_footprint`. Status topic **`/limo2_status`** (NOT namespaced). Scan only ~6 Hz.

### hiwonder1 / hiwonder2 (container `hiwonder_1`, `/home/ros2_hiwonder`)
* Nav2 1.1.20 from apt, composed into `component_container_isolated`; 2 lifecycle managers.
  Env needed: `MACHINE_TYPE=MentorPi_Mecanum LIDAR_TYPE=LD19 need_compile=True`.
* hiwonder1: `hiwonder_controller hiwonder1_start.launch.py` → `hiwonder_navigation navigation.launch.py`
  (MPPI **DiffDrive**). **Never set an MPPI sampling std to 0 for an axis the motion model uses**
  (Omni + `vy_std 0` ⇒ NaN costs, MPPI drives at bounds ignoring critics).
* hiwonder2: **mecanum heading-lock**: `mecanum_bringup.launch.py` → `navigation_mecanum.launch.py`
  (`nav2_params_mecanum.yaml`, `nav2_controller_mppi_mecanum.yaml`: Omni, `wz_max 0` — never rotates; strafes
  ≤0.25 m/s; `yaw_goal_tolerance 3.1`; BT `navigate_*_headinglock.xml` with DriveOnHeading instead of Spin).
  Parked facing −90°. Heading drifts with slip over many legs (re-align by hand occasionally).
* Tuning 2026-09-29 (both, backups `*.bak_pre_tune_20260929`, revert `python3 /home/ros2_hiwonder/hiwonder_tune.py
  revert`): EKF yaw-rate from **IMU only**; AMCL `update_min_d/a 0.10`, `max_beams 90`, particles 300–1000;
  inflation 0.30 / scaling 4.0; local costmap 20 Hz; MPPI 20 Hz (`model_dt 0.05`, `time_steps 40`, batch 1000);
  smoother decel −1.0. Result: AMCL correction jumps ≤3.6 cm, 0 missed control loops.
* **Gyro bias fix** in `hiwonder_driver_node.py` (backup `*.bak_pre_gyrobias_20260929`; hiwonder1 loads the
  `install/` copy, hiwonder2 the `src/` copy): learns the z-gyro bias while wheel odometry reads exactly zero and
  subtracts it (stand-still heading drift 13–22 °/min → <0.1 °/min). Keep a robot still ~3 s after start.
* Standard nav params on Hiwonders are **copies** in `install/` (edit src AND install); mecanum files are symlinks.
* Battery `/hiwonderN/battery_status` std_msgs/UInt16 in **mV** (2S, 6.9–8.4 V).
* Pi hosts had **no time sync** at all (fixed). hiwonder2's container leaves zombies (handled by the scripts).

### turtlebot1 (container `turtlebot3_core`, `/root/turtlebot3_ws`, symlink-install)
* Stock ROBOTIS `turtlebot3` humble + local edits by the user (env defaults in launch files, keepout in
  `navigation2.launch.py`, **modified `turtlebot3_node/src/dynamixel_sdk_wrapper.cpp`**).
* Added for the fleet (new files, originals untouched): `turtlebot3_bringup/launch/turtlebot1_start.launch.py`,
  `param/humble/burger_turtlebot1.yaml`, `turtlebot3_navigation2/launch/turtlebot1_navigation.launch.py`,
  `param/humble/turtlebot1.yaml`.
  * Frames `turtlebot1_*` (stock namespace support would give `turtlebot1/odom`): URDF via
    `xacro namespace:=turtlebot1_`, odometry frames in `burger_turtlebot1.yaml`, lidar `frame_id` param;
    drivers' own `namespace` param left empty.
  * **Namespace set on every Node** — a `TimerAction` inside a `GroupAction` loses `PushRosNamespace` (the lidar
    published plain `/scan`).
  * Nav2 params wrapped with **`RewrittenYaml(root_key='turtlebot1')`** — bare node keys only match root-namespace
    nodes, so without it every Nav2 node silently ran on defaults.
  * `turtlebot1.yaml`: Humble `behavior_server` (old file had Foxy `recoveries_server`), absolute
    `/turtlebot1/...` topics, DWB 0.22 m/s, `default_server_timeout 1000`, progress checker 0.25 m / 15 s,
    dock pose (0, 6.25, 180°).
* Container `.bashrc`: `ROS_DOMAIN_ID=0` (was 30), sources `ws_rmw_zenoh`, `RMW_IMPLEMENTATION=rmw_zenoh_cpp`.
* Battery `/turtlebot1/battery_state` sensor_msgs/BatteryState (V; 3S, alarm 11.0 V, full 12.6 V).
  **OpenCR stops answering (`There is no status packet!`) and `turtlebot3_ros` crashes ("stack smashing") on a
  flat battery** → no odom/TF. With battery removed (`present: false`, 0.05 V) RMF sees SoC 0 % → robot sits in
  "charging" and loses every bid.
* Cosmetic: wheel joints and `imu_link` frame not prefixed (RViz wheels don't animate).
* Navigation verified (scan match 91–94 %), but driving is slow/wobbly near the docks — local inflation 1.0 m
  (TurtleBot default) is the main suspect; MPPI/inflation tuning not done yet.

---

## 6. Open-RMF

* Laptop workspace `~/ros2_fleet` (RMF from source, `rmf.repos`). Run in `zenoh0` env:
  `rmf_traffic_schedule` → `rmf_task_dispatcher` → fleet adapters (see FLEET_README §8).
* EasyFullControl adapters (Python), one package per fleet; build with
  `colcon build --packages-select <pkg>` (**no `--symlink-install`** — breaks the `limo_msgs` build). Adapters
  read config + graph from `src/` paths given with `-c` / `-n`.

| Fleet | Package | Config (key values) |
|---|---|---|

> **Update 2026-12-22:** each robot now has its own fleet and adapter: `src/limo1_fleet`, `src/limo2_fleet`,
> `src/hiwonder1_fleet`, `src/hiwonder2_fleet`, `src/turtlebot1_fleet`. The table below is the older layout.

| `limo_fleet` | `src/limo_rmf_fleet/limo_fleet_adapter` | linear 0.25, footprint 0.20; tolerance chain Nav2 0.15 < merge 0.25 < gate 0.30 |
| `hiwonder_fleet` | `src/hiwonder_rmf_fleet/hiwonder_fleet_adapter` | linear **0.25** (mecanum strafe speed), footprint 0.18; 0.25 < 0.30 < 0.40 |
| `turtlebot_fleet` | `src/turtlebot_rmf_fleet/turtlebot_fleet_adapter` | linear 0.22, angular 1.0, footprint 0.12; 0.25 < 0.30 < 0.40 |

All: vicinity 0.60, `account_for_battery_drain: false` (real SoC read from the robot), `finishing_request:
charge`, `responsive_wait`, `max_delay 45`.

**RobotClientAPI features (all three):**
* **T1 pose from TF** `map → <base_frame>` (per-robot `base_frame` in `robot_ros_topics`), fallback to
  `amcl_pose`; `amcl_pose` (RELIABLE + TRANSIENT_LOCAL) used for the covariance gate (`COV_GATE 0.5`: state
  withheld when AMCL is unsure).
* **P2** heartbeat to watchdogs; **P6** per-robot command IDs (stale callbacks ignored), completion only on
  Nav2 SUCCEEDED **and** within `GATE_M` of the destination.
* **R1** aborted Nav2 goal re-sent up to 3× (1 s apart) unless RMF moved on.
* Registration waits ≤60 s per robot for pose + battery, then skips it (one offline robot no longer blocks
  the fleet).
* Battery: Limo LimoStatus V (3S 9.9–12.6), Hiwonder UInt16 mV (2S 6.9–8.4), TurtleBot BatteryState V (3S 11–12.6).

**Measured chain latency (2026-09-30, 115 legs):** RMF clearance → Nav2 accepted ~15 ms (max 0.3 s);
accepted → first cmd_vel 30–100 ms; leg done → next clearance ~2 ms. 0 retries needed, 0 network events.

**Tasks:** `~/ros2_fleet/wms_v2.py` publishes 17 one-place **patrol** requests to `/task_api_requests`
(ApiRequest JSON, RELIABLE + TRANSIENT_LOCAL); the dispatcher auctions each to the fleets (lowest cost wins);
the winning adapter drives it leg by leg via `/<robot>/navigate_to_pose`. ⚠ waypoint **"33" no longer exists**
→ task7 rejected. Test helper: `src/limo_rmf_fleet/scripts/dispatch_tasks.py A B` (one patrol).

---

## 7. Nav graph & docks

* Source: traffic-editor site file `~/ros2_fleet/mapy/caar_lab hall/rmf_map/caar_lab_hall_rmf_map.site.json`
  → `run.py` (site.json meters → building.yaml pixels, Y flipped, 20 px/m; **merges duplicate locations on one
  anchor** — a stray empty `limo1_dock` copy once wiped its charger flag) →
  `ros2 run rmf_building_map_tools building_map_generator nav caar_hall_rmf_map_three.building.yaml .` → `0.yaml`.
* Final graph (2026-10-02): **76 waypoints, 131 lanes, fully connected in both directions**, no duplicate
  names (duplicate "36" → right one renamed **42**). Installed (identical) in all three
  `src/*_rmf_fleet/nav_graph/0.yaml`; old graphs `0.yaml.bak_pre_newgraph_20261002`.
* Docks (x, y, yaw) — must equal each robot's Nav2 AMCL `initial_pose` (all updated 2026-10-03, backups
  `*.bak_pre_newdocks_20261003`):

| limo1_dock | limo2_dock | hiwonder1_dock | hiwonder2_dock | turtlebot_dock |
|---|---|---|---|---|
| (0, 2.90, 180°) | (0, 3.75, 180°) | (0, 4.60, 180°) | (0, 5.40, −90° mecanum) | (0, 6.25, 180°) |

* Waypoints were renumbered when the graph was redrawn — saved tasks using old numbers go elsewhere.

---

## 8. Data flow (for dashboards / other tools)

See `FLEET_README.md` §5–6 for every topic with types. Key points:
* Any ROS 2 Humble node with **rmw_zenoh (Zenoh 1.8.0)** as a client of `tcp/192.168.0.140:7447`,
  domain 0, sees the whole fleet. Browser dashboards: `rosbridge_server` on the laptop in the `zenoh0` env.
* Best aggregated sources: `/fleet_state_update` (JSON, per robot status/battery 0–1/location/task),
  `/task_state_update` (JSON), `/fleet_states` (rmf_fleet_msgs, 20 Hz), `/task_api_responses`,
  `/dispatch_states`, `/nav_graphs`.
* Raw robot data: `/<robot>/scan`, `odom`, `amcl_pose`, `plan`, costmaps; poses via `/tf`
  `map → <robot>_base_footprint` (limo1: `limo1_base_link`).

---

## 9. Verification recipes

```bash
./Fleet_Zenoh.sh status                     # per robot: processes, nav ACTIVE, router drops, watchdog
zenoh0; ros2 daemon stop
ros2 topic hz /limo1/scan                    # ~10 Hz (limo2 ~6)
ros2 run tf2_ros tf2_echo map limo1_odom     # localized?
python3 ~/Desktop/scan_match_check.py <robot> <robot's own map yaml>   # >85 % = localized
./Monitor_Network.sh 30                      # network reliability
python3 ~/ros2_fleet/tools/rmf_chain_monitor.py 20   # RMF → Nav2 latency while tasks run
```
Robot logs: `<ws>/zenoh_logs/{router,hw,nav,watchdog}.log`. Laptop router: `~/robust_zenohd.log`.
Adapter logs: `~/.ros/log/python3_<pid>_*.log`.

---

## 10. Open items / known issues (as of 2026-10-03)

1. **limo1 lidar port** `/dev/ttyUSB1` hard-coded → use `/dev/ydlidar` (check limo2 too). Not applied.
2. **robot_zenoh.sh** should FAIL when a driver dies after the bringup check or odom stops (TurtleBot case).
3. **TurtleBot**: charge/fit battery; if OpenCR still drops on a full battery inspect the user-modified
   `dynamixel_sdk_wrapper.cpp`. Pending (user requested): MPPI + lower inflation (1.0 → ~0.30) + possibly EKF,
   repeated-task path tests. Optional adapter change: treat `present: false` (external power) as 100 %.
4. **Pending user decisions:** Nav2 goal tolerance 0.25 → 0.10 m (Hiwonders); Hiwonder speed increase
   (0.30 → 0.40; mecanum 0.35 fwd / 0.30 strafe) — raise RMF limits with it.
5. `wms_v2.py`: replace waypoint "33"; fix the "All 3 tasks" log line.
6. Delete `/root/ws_nav2_humble` on limo1 once `/workspace` is fully verified (user-approved plan).
7. limo2 scan 6 Hz (check lidar frequency setting). hiwonder2 mecanum heading drift (consider a small heading
   correction instead of `wz_max 0`).
8. Laptop map copy `~/ros2_fleet/mapy/caar_lab hall/caarlab_hall_edited.pgm` differs from the robots' map — sync
   if RViz/RMF on the laptop must align exactly.
9. Update the old DDS-era cheat sheet `~/Desktop/cmds_fleet` if needed (RMF commands there are still correct).

---

## 11. Working conventions with this user

* **Ask before launching robots/hardware**, especially after a reboot ("who asked you to launch it").
  Analyse → propose → wait for OK before edits when asked to "check" something.
* Keep answers concise; don't waste tokens; avoid question pop-ups.
* **Every edit gets a dated backup** (`*.bak_<reason>_<date>`); move unused files to `dumps*` folders, never delete.
* Reuse existing containers; don't `docker run` new ones. Robot workspaces differ in copy- vs symlink-install —
  check which file a robot actually loads (`readlink -f`, `ros2 param get`) before editing.
* Verify on hardware after every change (live `ros2 param get`, TF, scan-match, logs) — a launch "OK" is not proof.
* Never `pkill -f <pattern>` from a shell whose own command line contains the pattern (it kills itself).
