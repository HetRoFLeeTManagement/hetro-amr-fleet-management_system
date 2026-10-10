# Fleet launcher scripts — how the AMRs are switched on

Everything here runs on the **hub laptop** (192.168.0.140, Fleet Wi-Fi 192.168.0.0/24). The dashboard's
Fleet control calls these same scripts, so the commands below and the dashboard buttons do the same thing.

| File | Role |
|---|---|
| `robust_zenohd.sh` | The laptop **Zenoh router** (port 7447), restarted automatically if it dies. Start it first; every robot router connects to it. |
| `Fleet_Zenoh.sh` | Main launcher: `start` / `stop` / `status` [`--robots limo1,limo2,…`], `router-stop`. For each robot: clock check → copies `robot_zenoh.sh` to the robot → starts router → bringup (drivers) → Nav2 → RMF watchdog (→ limo2 jack server). |
| `fleet_zenoh/robot_zenoh.sh` | Runs **on each robot** (bare metal or inside its Docker container): starts its own `rmw_zenohd` linked to the laptop router, then the stack; logs to `<workspace>/zenoh_logs/{router,hw,nav,watchdog,payload}.log`. |
| `fleet_common.sh` | Shared settings: robot names, users, MAC addresses, Docker container names, workspaces, fleet names, SSH helper `rsh`. **Passwords are placeholders here** — put the real ones in your local copy only (`chmod 600`), never commit them. |
| `Monitor_Network.sh` | Optional Wi-Fi / Zenoh link monitor. |

## Topology (rmw_zenoh only, no DDS)
```
laptop: robust_zenohd.sh (router :7447)  ← RMF schedule, dispatcher, fleet adapters, dashboard bridge (clients)
   ↑ tcp
robot:  rmw_zenohd (own router)  ← that robot's drivers, Nav2, watchdog (clients of localhost:7447)
```
Clocks: chrony on the laptop serves time; robots use systemd-timesyncd with `NTP=192.168.0.140`
(Zenoh drops data when clocks differ by more than ~0.5 s).

## Typical start (by hand)
```bash
./robust_zenohd.sh &                       # 1. laptop router
./Fleet_Zenoh.sh start --robots limo1,limo2  # 2. robot stacks (robots parked on their docks)
./Fleet_Zenoh.sh status
# 3. RMF + dashboard: see ../../docs/USER_GUIDE.md (or use the dashboard: Fleet control → Start, "then start RMF")
./Fleet_Zenoh.sh stop --robots limo1,limo2
```
Laptop shells talk to the fleet with the client environment:
```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/192.168.0.140:7447"]'
```

## Building rmw_zenoh from source (ROS 2 Humble)
Needed on the laptop and on every robot (the Humble apt package is older than what this fleet uses).
```bash
# Rust toolchain (zenoh_cpp_vendor compiles zenoh-c with cargo)
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y && source ~/.cargo/env

mkdir -p ~/ws_rmw_zenoh/src && cd ~/ws_rmw_zenoh/src
git clone -b humble https://github.com/ros2/rmw_zenoh.git     # fleet uses 0.1.10 (commit ec2e2de)
cd ~/ws_rmw_zenoh
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y --rosdistro humble
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release           # first build downloads zenoh: needs internet, takes a while (Jetson: 20-40 min)

# use it (add to ~/.bashrc)
source ~/ws_rmw_zenoh/install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 run rmw_zenoh_cpp rmw_zenohd                              # test: "Started Zenoh router with id …"
```
Tips: build the **same rmw_zenoh version on all machines**; on a Jetson add `--parallel-workers 2` if it runs out of memory;
inside a robot container build in the container's workspace.
