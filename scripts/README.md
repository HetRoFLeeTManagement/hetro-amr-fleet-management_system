# scripts — everything that turns the fleet on, off, and runs it

All fleet scripts in one place (since 2026-10-27; before: `~/Desktop` and `src/vda5050_connector/launcher`).
Every script finds the workspace from its own location, so `ros2_fleet` can be cloned into any folder.
The dashboard (`~/ros2_fleet/fms_dashboard/dashboard`) runs these same scripts.

```
scripts/
├── fleet_common.sh     shared by everything: robot list, IPs, SSH users, containers, workspaces
├── fleet_credentials.example   template for ~/.limo_fleet_credentials (robot SSH passwords - only there, never in git)
├── vda5050/            NORMAL mode: ROS stays on each machine, robots <-> laptop = VDA 5050 JSON over MQTT
├── zenoh/              FALLBACK mode: rmw_zenoh, every robot's ROS graph linked to the laptop router
└── tasks/              task generator (sends demo tasks to Open-RMF)
```

## What each file does

| File | Runs on | Input | Output / effect |
|---|---|---|---|
| `fleet_common.sh` | laptop (sourced, not run) | `~/.limo_fleet_credentials` (passwords), `~/.limo_ips` (robot IPs) | arrays `ROBOTS`, `USER`, `CTR`, `WS`, …; function `rsh` (SSH to a robot), `load_credentials` |
| `vda5050/Fleet_VDA.sh` | laptop | `start\|stop\|status\|deploy\|logs\|clock\|bringup\|nav\|watchdog\|payload\|vda\|stop-own [--robots a,b]` | copies `robot_vda.sh` + DDS file to each robot over SSH and runs it there; prints `[robot] …` lines + `RESULT: OK/FAIL` |
| `vda5050/robot_vda.sh` | each robot (copied there by `Fleet_VDA.sh`) | same commands | starts 1 bringup → 2 Nav2 → 3 RMF watchdog (+ jack server on limo2) → 4 VDA 5050 node; logs in `<robot workspace>/vda_logs/` |
| `vda5050/rmf_vda.sh` | laptop | `start\|add\|stop\|status [limo1 limo2 hiwonder turtlebot]` | VDA 5050 bridge + Open-RMF (schedule, dispatcher, adapters); logs in `~/ros2_fleet/log/vda_rmf/` |
| `vda5050/robot_wifi_setup.sh` | each robot host | robot sudo password | Wi-Fi power save off, country IN, auto-connect only to `fleet` |
| `vda5050/fault_inject.sh` | laptop, tests only | `freeze N \| crash N \| wifi-drop <robot> N` | freezes / crashes the bridge or drops a robot's Wi-Fi on purpose |
| `vda5050/wifi_watch.py` | laptop | `--robots a,b --period 10` | live ping / signal / MQTT load table (read-only) |
| `vda5050/rmf_task_watch.py` | laptop | `--log FILE` | follows RMF task states (read-only) |
| `vda5050/rmf_send_task.py` | laptop | `<fleet> <robot> <n>` | sends patrol tasks to one robot |
| `zenoh/Fleet_Zenoh.sh` | laptop | `start\|stop\|status\|router-stop [--robots a,b]` | laptop Zenoh router + robot stacks in Zenoh mode (copies `robot_zenoh.sh` to each robot) |
| `zenoh/robot_zenoh.sh` | each robot (copied by `Fleet_Zenoh.sh`) | same commands | robot's own Zenoh router → bringup → Nav2 → watchdog; logs in `<robot workspace>/zenoh_logs/` |
| `zenoh/robust_zenohd.sh` | laptop | – | laptop Zenoh router with auto-restart; log `~/robust_zenohd.log` |
| `zenoh/Monitor_Network.sh` + `fleet_net_monitor.py` | laptop | `[minutes]` | network monitor (ping, Wi-Fi, odom gaps over Zenoh); logs `~/ros2_fleet/log/netmon_*` |
| `tasks/wms_v2.py` | laptop | – (task list inside the file) | publishes patrol tasks on `/task_api_requests`; the dashboard reads its task list for the demo |

## How to run (VDA 5050 mode, normal)

Robots on their docks first (facing 180°, hiwonder2 at −90°).

```bash
cd ~/ros2_fleet/scripts/vda5050
./Fleet_VDA.sh start --robots limo1,hiwonder1,hiwonder2,turtlebot1
for s in bringup nav watchdog payload vda; do ./Fleet_VDA.sh $s --robots limo2; done   # limo2 = shared robot
./rmf_vda.sh start limo1 limo2 hiwonder turtlebot
cd ~/ros2_fleet && source src/vda5050_connector/dds/env_localhost.sh && python3 scripts/tasks/wms_v2.py
./rmf_vda.sh stop ; ./Fleet_VDA.sh stop ; ./Fleet_VDA.sh stop-own --robots limo2      # stop
```

Or use the dashboard: `cd ~/ros2_fleet/fms_dashboard/dashboard && npm run control` (terminal 1) and `npm run dev`
(terminal 2), then http://localhost:5173. Use one way per session (terminal or dashboard), not both.

## Old paths still work (links, only on the original fleet laptop)
`~/Desktop/Fleet_Zenoh.sh`, `~/Desktop/Monitor_Network.sh`, `~/Desktop/robust_zenohd.sh`, `~/Desktop/fleet_common.sh`,
`~/ros2_fleet/src/vda5050_connector/launcher` and `~/hetro-amr-fleet-management_system` are symlinks to the new places.
The scripts resolve their own folder through links, so either path runs the same file. The links can be removed any time.
