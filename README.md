# ros2_fleet — heterogeneous AMR fleet (ROS 2 Humble · Open-RMF · VDA 5050 · web dashboard)

One workspace for the whole fleet: 5 robots (2 × AgileX Limo, 2 × Hiwonder mecanum, 1 × TurtleBot3) run by
**Open-RMF** on one laptop (the FMS). The laptop talks to the robots with **VDA 5050 JSON over MQTT**; ROS 2 traffic
stays inside each machine (CycloneDDS on 127.0.0.1). A **web dashboard** starts/stops everything and shows the fleet.
A Zenoh mode (rmw_zenoh) is kept as a fallback.

```
robot (ROS 2 + Nav2) ──VDA 5050 JSON / MQTT over Wi-Fi──▶ laptop: Mosquitto ─ VDA bridge ─ Open-RMF ─ dashboard
```

---

## 1. Folder structure

```
ros2_fleet/
├── README.md               this file
├── dependencies.repos      run `vcs import . < dependencies.repos` once: fetches thirdparty/ and fms_dashboard/
├── scripts/                ★ everything that starts / stops / runs the fleet          → scripts/README.md
│   ├── fleet_common.sh         robot inventory: names, IPs, SSH users, containers, workspaces (sourced by all)
│   ├── fleet_credentials.example   template for ~/.limo_fleet_credentials (robot SSH passwords, never in git)
│   ├── vda5050/                NORMAL mode: Fleet_VDA.sh (robots), robot_vda.sh (runs on a robot), rmf_vda.sh (bridge + RMF),
│   │                           wifi_watch.py, rmf_task_watch.py, rmf_send_task.py, fault_inject.sh, robot_wifi_setup.sh
│   ├── zenoh/                  FALLBACK mode: Fleet_Zenoh.sh, robot_zenoh.sh, robust_zenohd.sh, Monitor_Network.sh
│   └── tasks/wms_v2.py         demo task generator (patrol tasks to RMF)
├── src/                    ROS 2 packages (colcon)
│   ├── limo1_fleet/            RMF fleet adapter for limo1        (config/, nav_graph/, limo1_fleet_adapter/)
│   ├── limo2_fleet/            RMF fleet adapter for limo2 + screw-jack delivery (esp32_jack/, apriltag_test/, camera_calibration/)
│   ├── hiwonder_rmf_fleet/     RMF fleet adapter for hiwonder1 + hiwonder2 (robot_side/ = files that run on the robots)
│   ├── turtlebot_rmf_fleet/    RMF fleet adapter for turtlebot1
│   ├── limo_rmf_fleet/         old combined Limo adapter (not run; keeps the Limo robot-side watchdog + shared nav graph)
│   ├── limo_msgs/              LimoStatus message (Limo battery)
│   ├── vda5050_connector/      VDA 5050: laptop bridge + robot node + DDS config (COLCON_IGNORE: built on its own, step 4.3)
│   ├── rmf/                    Open-RMF sources (pinned commits, see docs/upstream_sources.repos)
│   └── rmw_zenoh/              rmw_zenoh 0.1.11 sources (Zenoh fallback)
├── thirdparty/             (fetched) 3 vendor packages Open-RMF needs
├── fms_dashboard/          (fetched) the dashboard — its own GitHub repo; the app is fms_dashboard/dashboard/
├── dashboard_data/         dashboard settings: communication mode, saved task sets
├── mapy/                   maps and RMF site files (source of the nav graphs)
├── tools/                  analysis: leg_quality.py, rmf_chain_monitor.py; maps/ helpers
├── docs/                   upstream_sources.repos (provenance), manuals/ (local PDFs, not in git)
├── backup/                 old files and backups (local only, not in git, not built)
└── build/ install/ log/    created by colcon (not in git)
```

---

## 2. What to install (laptop, once)

**OS:** Ubuntu 22.04 (or Pop!_OS 22.04) with **ROS 2 Humble** installed
([docs.ros.org/en/humble/Installation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), `ros-humble-desktop`).

```bash
sudo apt update
sudo apt install -y git curl python3-colcon-common-extensions python3-vcstool python3-rosdep \
    ros-humble-rmw-cyclonedds-cpp \
    mosquitto mosquitto-clients python3-paho-mqtt python3-jsonschema python3-yaml \
    sshpass chrony
```

| Tool | Why |
|---|---|
| colcon, vcstool, rosdep | build, fetch dependencies, install ROS dependencies |
| ros-humble-rmw-cyclonedds-cpp | ROS middleware used inside each machine (VDA 5050 mode) |
| mosquitto (+ clients) | MQTT broker on the laptop (VDA 5050 messages) |
| python3-paho-mqtt, -jsonschema, -yaml | VDA 5050 bridge (MQTT client, VDA 5050 schema check, configs) |
| sshpass | fleet scripts log in to the robots over SSH |
| chrony | the laptop is the robots' time server (works without internet) |
| **Node.js ≥ 20.19** + npm | the dashboard — e.g. `curl -fsSL https://deb.nodesource.com/setup_22.x \| sudo -E bash - && sudo apt install -y nodejs` |
| **Rust ≥ 1.88** (rustup) | only to build `rmw_zenoh` (Zenoh fallback) — `curl --proto '=https' -sSf https://sh.rustup.rs \| sh` (Ubuntu's apt rustc is too old) |

---

## 3. Get the code

```bash
cd ~
git clone -b ros2_fleet_with_vda5050 https://github.com/rohithmeti/ros2_fleet.git   # or the branch you pushed
cd ros2_fleet
vcs import . < dependencies.repos      # thirdparty/ (Open-RMF vendors) + fms_dashboard/ (dashboard repo, branch fms_dashboard_vda5050+zenoh)
```

---

## 4. Build

```bash
cd ~/ros2_fleet
source /opt/ros/humble/setup.bash
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src thirdparty --ignore-src -y --rosdistro humble --skip-keys gz_fuel_tools_vendor
```
(`gz_fuel_tools_vendor` is only needed by the RMF map-editor tools, which the fleet does not use.)

### 4.1 Fleet packages (Open-RMF + adapters + messages + rmw_zenoh)
```bash
colcon build --packages-up-to \
    rmf_fleet_adapter_python rmf_task_ros2 rmf_traffic_ros2 limo_msgs \
    limo1_fleet_adapter limo2_fleet_adapter hiwonder_fleet_adapter turtlebot_fleet_adapter rmw_zenoh_cpp \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
```
Builds 31 packages; about 16 minutes from scratch on the 20-thread fleet laptop (slower machines: longer) (verified 2026-10-27 with a fresh copy that sourced
only `/opt/ros/humble`). The Rust part (`zenoh_cpp_vendor`) downloads crates the first time, so it needs internet.
* No Rust installed? Add `--packages-skip zenoh_cpp_vendor rmw_zenoh_cpp` (and drop `rmw_zenoh_cpp` from the list):
  VDA 5050 mode works without it; only the Zenoh fallback needs it.
* Everything in `src/` (also RMF visualisation and the traffic editor, needs more apt packages):
  `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`.
* After editing an adapter: `colcon build --packages-select limo1_fleet_adapter` (adapters are installed copies — rebuild them).

| Package (built in 4.1) | What it is |
|---|---|
| `rmf_traffic_ros2` | RMF traffic schedule node (`rmf_traffic_schedule`) |
| `rmf_task_ros2` | RMF task dispatcher (`rmf_task_dispatcher`) |
| `rmf_fleet_adapter_python` | Python API (`rmf_adapter`, EasyFullControl) the 4 adapters use |
| `limo1_fleet_adapter`, `limo2_fleet_adapter`, `hiwonder_fleet_adapter`, `turtlebot_fleet_adapter` | our RMF fleet adapters (one per fleet) |
| `limo_msgs` | `LimoStatus` (Limo battery voltage) |
| `rmw_zenoh_cpp` | Zenoh middleware (fallback mode only) |

### 4.2 Source it
```bash
source ~/ros2_fleet/install/setup.bash
```

### 4.3 VDA 5050 bridge + robot node (own install space, `--symlink-install`)
```bash
cd ~/ros2_fleet/src/vda5050_connector
colcon build --base-paths laptop_side/fleet_vda5050_bridge amr_side/fleet_vda5050_robot --symlink-install
# optional unit tests:
python3 -m pytest -q laptop_side/fleet_vda5050_bridge/test amr_side/fleet_vda5050_robot/test
```
Every laptop terminal that runs ROS in VDA 5050 mode first does
`source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh` (ROS 2 + this workspace + CycloneDDS on 127.0.0.1).
The scripts and the dashboard do that by themselves.

### 4.4 Dashboard
```bash
cd ~/ros2_fleet/fms_dashboard/dashboard
npm ci                      # installs node_modules (about 20 s)
```
The dashboard finds the workspace from its own location (`fms_dashboard/dashboard/server/` → `ros2_fleet/`), so the
workspace can live in any folder. Override with `ROS2_FLEET=/path/to/ros2_fleet` if needed.

---

## 5. Configure for your site (once)

| What | Where | This fleet |
|---|---|---|
| Robot SSH passwords | `cp scripts/fleet_credentials.example ~/.limo_fleet_credentials && chmod 600 ~/.limo_fleet_credentials`, then fill in | — |
| Robot IPs | `~/.limo_ips` (`IP_limo1=192.168.0.179` …, one line per robot) | .179, .141, .106, .197, .246 |
| Robot users / containers / workspaces | `scripts/fleet_common.sh` (arrays `USER`, `CTR`, `WS`) and `scripts/vda5050/Fleet_VDA.sh` (per-robot arrays) | see the files |
| MQTT broker (laptop) | `/etc/mosquitto/conf.d/fleet.conf`: `listener 1883 0.0.0.0` and `allow_anonymous true` → `sudo systemctl restart mosquitto` | closed Fleet Wi-Fi |
| Laptop IP the robots use | `src/vda5050_connector/amr_side/fleet_vda5050_robot/config/<robot>.yaml` (`mqtt.host`) | 192.168.0.140 |
| Time server | `/etc/chrony/chrony.conf`: `allow 192.168.0.0/24` + `local stratum 10`; robots: `systemd-timesyncd` `NTP=<laptop IP>` | done |
| RMF fleets, speeds, docks | `src/<fleet>/config/*_fleet_config.yaml`, nav graph `src/<fleet>/nav_graph/0.yaml` | 4 fleets, map `L1` |

**Each robot** needs: ROS 2 Humble with its own bringup + Nav2 + map, `ros-humble-rmw-cyclonedds-cpp`,
`python3-paho-mqtt`, the RMF watchdog (`src/*/robot_side/rmf_watchdog.py`), time sync to the laptop, and Wi-Fi set up
(`scripts/vda5050/robot_wifi_setup.sh`). Then, from the laptop, `scripts/vda5050/Fleet_VDA.sh deploy` copies and builds
the VDA 5050 robot node on every robot.

---

## 6. Run

**With the dashboard** (two terminals):
```bash
cd ~/ros2_fleet/fms_dashboard/dashboard && npm run control      # control server (port 8787): runs the scripts
cd ~/ros2_fleet/fms_dashboard/dashboard && npm run dev          # web page → http://localhost:5173
```
Then in the page: choose VDA 5050 mode → **Start robots** → **Start fleet management** → submit tasks.
Before closing the dashboard press **Stop robots** and **Stop fleet management** (RMF and the bridge keep running otherwise).

**From terminals** (same result, no dashboard) — robots on their docks first:
```bash
cd ~/ros2_fleet/scripts/vda5050
./Fleet_VDA.sh start --robots limo1,hiwonder1,hiwonder2,turtlebot1
./rmf_vda.sh start limo1 limo2 hiwonder turtlebot
source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh && python3 ~/ros2_fleet/scripts/tasks/wms_v2.py
./rmf_vda.sh stop ; ./Fleet_VDA.sh stop
```
Use one way per session. Details for every script: `scripts/README.md`.

---

## 7. Not in git (on purpose)
`build/`, `install/`, `log/` (colcon output) · `thirdparty/`, `fms_dashboard/` (fetched by `dependencies.repos`) ·
`backup/` (old files) · `docs/manuals/` (large PDFs) · `~/.limo_fleet_credentials` (passwords, outside the repo).
