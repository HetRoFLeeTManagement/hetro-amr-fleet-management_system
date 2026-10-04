# HetRo AMR Fleet Management System

A fleet management system (FMS) for a **heterogeneous fleet of autonomous mobile robots** — AgileX Limo,
Hiwonder MentorPi and TurtleBot3 — coordinated by **[Open-RMF](https://www.open-rmf.org/)** over
**ROS 2 Humble + rmw_zenoh**. One web dashboard starts and stops the robots and RMF, generates tasks
(the same way `wms_v2.py` does), shows every task's way through RMF — dispatcher, auction, bids, award,
execution node by node — and the live state of every robot.

![Live dashboard: 1/5 robots online, turtlebot1 won task #4 (WP 17) and is queued to execute it; robots panel with E-STOP, Set pose and Nav goal per robot; the CAAR Lab hall nav graph](docs/images/dashboard.png)

*Live dashboard (branch `feature/system-control`): turtlebot1 online and dispatched with task #4; the other
robots charging (offline); KPI tiles over 43 generated tasks.*

---

## Contents

1. [What it does](#1-what-it-does)
2. [How it works — architecture](#2-how-it-works--architecture)
3. [How it connects to the AMRs](#3-how-it-connects-to-the-amrs)
4. [How it connects to Open-RMF (FMS)](#4-how-it-connects-to-open-rmf-fms)
5. [Features, screen by screen](#5-features-screen-by-screen)
6. [What changed compared to the earlier version](#6-what-changed-compared-to-the-earlier-version)
7. [Repository layout — every file](#7-repository-layout--every-file)
8. [Setup and running](#8-setup-and-running)
9. [Manual commands (without the dashboard)](#9-manual-commands-without-the-dashboard)
10. [Control-server API](#10-control-server-api)
11. [Safety, limitations and known issues](#11-safety-limitations-and-known-issues)
12. [How it was tested](#12-how-it-was-tested)

---

## 1. What it does

| Area | What you can do from the dashboard |
|---|---|
| **Fleet control** | One button (*Start fleet* → *Starting…* → *Fleet 4/5 on*). Per robot: is it on the Fleet Wi-Fi, is its Zenoh router linked to the laptop, battery; start/stop robots one by one or together and watch each go **Clock → Router → Bringup → Nav2 → Watchdog**; then start Open-RMF (traffic schedule → dispatcher → fleet adapters) in the same click. |
| **Robots** | Live status (Offline / Starting / Idle / Moving / Bidding / Dispatched / Executing / Returning / Charging), battery %, speed, position on the nav graph ("At WP 12", "WP 9 → WP 15", "node 3/7"), topic rates. |
| **Map** | Every robot at its real pose (smooth, time-stamped playback); offline robots as grey ghosts at their docks; the **lanes and nodes RMF planned** for each robot drawn in its colour, node by node. |
| **Task generation** | *Single location* (1 place = 1 task), *Multiple locations* (N places = N tasks), *Demo tasks* (the list in `wms_v2.py`) — from a list or by clicking the map. Sent **exactly like `wms_v2.py`**. |
| **Task flow** | Each task card: Created → Allocation → Bidding (each fleet's bid) → Winner (+ next best) → Dispatch → Execute (node progress) → Done, plus its full RMF log. **Allocation** tab: the auction live (every AMR bidding → **WON** / not won) and each AMR's current task, queue and completed count. **Activity** tab: every RMF event. KPIs. |
| **Operator controls** | Cancel all tasks, All to docks, **Global E-STOP** and per-robot E-STOP (software stop through RMF + Nav2), Cancel task. |
| **Manual / debugging** | Per robot: **Set pose** (RViz *2D Pose Estimate*), **Nav goal** (RViz *2D Goal Pose*), **Cancel goal** — drawn on the map. **Developer**: live terminal of every process (robot bringup / Nav2 / routers / watchdog over SSH, RMF processes, launcher). |
| **Demo** | The built-in simulator of the site and fleet (header *Demo*, or `?source=mock`). |

---

## 2. How it works — architecture

```
 Browser (React app, http://localhost:5173)
   │  REST + Server-Sent Events, proxied by Vite at /api
   ▼
 dashboard/server/control-server.mjs        Node.js, 127.0.0.1:8787, no npm dependencies
   │
   ├── runs ~/Desktop/Fleet_Zenoh.sh start|stop|status   → SSH to each robot → robot_zenoh.sh
   ├── runs the Open-RMF processes (schedule, dispatcher, fleet adapters) in the zenoh0 environment
   ├── streams log files / robot logs (SSH tail -F) to the Developer terminals
   └── keeps dashboard/server/fleet_bridge.py running   (one rclpy node, zenoh0 environment)
           │   reads: robot topics + the whole RMF task flow       writes: task requests, E-STOP,
           │                                                        pose estimate, Nav2 goal
           ▼
   laptop Zenoh router  tcp/192.168.0.140:7447   (robust_zenohd.sh)
           ▲   one TCP link per robot
   ┌───────┴──────────┬───────────────────┬──────────────────────┐
 limo1/limo2      hiwonder1/hiwonder2    turtlebot1         each robot: its own Zenoh router,
                                                            drivers, Nav2 + AMCL, RMF watchdog
```

* **Frontend** (`dashboard/src`): React + TypeScript + Vite, state in zustand. Everything talks to a backend
  only through the `FleetAdapter` interface: `LiveFleetAdapter` (default, the real fleet) or
  `MockFleetAdapter` (the simulator, *Demo*).
* **Control server** (`dashboard/server/control-server.mjs`): the only process that touches the system —
  starts/stops robots and RMF, relays the bridge's data to every open browser (SSE), accepts commands.
  Start/stop/command requests are accepted **only from the hub laptop itself** (`CONTROL_ALLOW_LAN=1` to allow
  the Wi-Fi). Logs: `~/ros2_fleet/log/dashboard_control/`.
* **Fleet bridge** (`dashboard/server/fleet_bridge.py`): one ROS 2 node, a client of the laptop Zenoh router —
  sees exactly what RViz sees. JSON lines out (telemetry 10 Hz, RMF snapshot on change), JSON commands in.

---

## 3. How it connects to the AMRs

**Middleware.** All machines run ROS 2 Humble with `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, `ROS_DOMAIN_ID=0`
(no DDS). **Each robot runs its own Zenoh router**; its nodes are clients of that local router, and the robot
router keeps one TCP link to the laptop router `tcp/192.168.0.140:7447`. Everything on the laptop (RMF, the
bridge, RViz) is a client of the laptop router (the `zenoh0` alias). Details and the reasons behind this
topology: [`docs/fleet/FLEET_KNOWLEDGE_BASE.md`](docs/fleet/FLEET_KNOWLEDGE_BASE.md).

**Starting / stopping robots** — `fleet/launcher/Fleet_Zenoh.sh` (the dashboard calls the copy on the
Desktop, see §8). For each robot, in parallel, over SSH (`fleet_common.sh`: robots found **by MAC address**,
users, containers, workspaces):
1. clock check — NTP offset to the laptop must be < 400 ms (Zenoh drops data > 500 ms off);
2. `docker start` the robot's existing container (never `docker run`), copy in `robot_zenoh.sh`;
3. `robot_zenoh.sh start`: **router** → **bringup** (drivers) → **navigation** (waits for Nav2 "Managed nodes
   are active") → **RMF watchdog** → `RESULT: OK | FAIL <reason>`.
The control server parses that output line by line into the five stages the dashboard shows.

**"Is it on the Wi-Fi / linked?"** (`GET /api/amr/reach`): the robot's MAC in the kernel neighbour table +
SSH port open = *on the Fleet Wi-Fi* (the robots drop ICMP); an established TCP connection from its IP on
the laptop router port 7447 = *Zenoh linked*.

**Live robot data** — `fleet_bridge.py` subscribes per robot (read-only):

| Data | Source |
|---|---|
| pose (with its TF time stamp) | TF `map → <robot>_base_footprint` (`limo1_base_link`), fallback `/<robot>/amcl_pose` |
| speed, turn rate | `/<robot>/odom` |
| battery % | `/limo1/status`, `/limo2_status` (LimoStatus V, 9.9–12.6), `/hiwonderN/battery_status` (UInt16 mV, 6.9–8.4), `/turtlebot1/battery_state` (V, 11.0–12.6) — same maps as the RMF fleet adapters |
| online | `/odom` or `/scan` within the last 3 s |
| topic rates | odom, scan, amcl_pose, battery |

**Manual control** publishes `/<robot>/initialpose` (PoseWithCovarianceStamped, frame `map`, covariance
0.25 / 0.25 / 0.0685 like RViz) and `/<robot>/goal_pose` (PoseStamped), and cancels Nav2 goals through
`/<robot>/navigate_to_pose/_action/cancel_goal`.

**Robot logs** (Developer terminals): `ssh <user>@<ip> [docker exec <container>] tail -F
<workspace>/zenoh_logs/{router,hw,nav,watchdog}.log` through `fleet_common.sh`'s `rsh`.

---

## 4. How it connects to Open-RMF (FMS)

RMF runs on the laptop: `rmf_traffic_schedule`, `rmf_task_dispatcher`, and one EasyFullControl fleet
adapter per fleet (`limo_fleet`, `hiwonder_fleet`, `turtlebot_fleet`, packages in `~/ros2_fleet/src`, versioned
here in [`fleet_adapters/`](fleet_adapters/README.md)).
The dashboard starts them in that order; **an adapter is started only for fleets with a robot online**, and
when robots of a fleet come up while RMF runs, that fleet's adapter is started automatically (an adapter
registers only the robots that are up when it starts).

### Task generation — same mechanism as `wms_v2.py`
Every task is one patrol request, built by the verbatim `make_patrol()` of [`fleet/wms/wms_v2.py`](fleet/wms/wms_v2.py):
```json
{"type": "dispatch_task_request",
 "request": {"category": "patrol", "description": {"places": ["3"], "rounds": 1}, "requester": "wms"}}
```
`ApiRequest` on `/task_api_requests`, `request_id` = `wms_<prefix>_<uuid4[:8]>` (demo tasks keep their
`task1…task17` prefixes, dashboard tasks use `dash1, dash2…`), QoS RELIABLE + TRANSIENT_LOCAL depth 10,
published by a **short-lived publisher** (created, 1 s for discovery, publish, closed — as the script, which
exits). Two additions, found necessary on the live system:
* **Pacing: one request every 0.2 s.** The dispatcher subscribes with `keep_last(10)`: a batch of 41 sent at
  once reached it as only the last 10 (live, 2026-10-04). `wms_v2.py` has the same limit for > 10 tasks.
* **Resend with the same request id** after 5 s without an answer (max 3 tries). The dispatcher remembers
  answered request ids and replies to a repeat without creating a second task.

The demo list is read **from `~/ros2_fleet/wms_v2.py` itself** (`GET /api/wms/demo`), so editing the script
changes the dashboard's demo tasks.

### Following a task through RMF
`fleet_bridge.py` joins everything RMF says about one task into a record keyed by its request id:

| Stage | RMF topic |
|---|---|
| generated | `/task_api_requests` (also requests from other clients, e.g. `python3 wms_v2.py`) |
| accepted / rejected, RMF task id | `/task_api_responses` |
| auction opened (window) | `/rmf_task/bid_notice` |
| each fleet's bid: robot, finish time, cost | `/rmf_task/bid_response` |
| award, dispatch, failed to assign | `/dispatch_states` |
| queued / executing / completed, assigned robot, movement legs, *waiting for traffic* | `/task_state_update` |
| robot status, battery, current task, commission | `/fleet_state_update` |
| fleet adapter alive | `/rmf_fleet_heartbeat` |
| **the path RMF planned** (lanes + nodes) | `/rmf_traffic/itinerary_set` / `_extend` / `_clear` + `/rmf_traffic/participants` |

**Who wins an auction:** the dispatcher uses **`QuickestFinishEvaluator`** — the fleet whose robot would
**finish the task first** wins (checked in `rmf_task_ros2` and against 16 live auctions). The dashboard shows
bids as finish times. Within a fleet, the adapter bids with the robot that can do it soonest.

**Routes:** each robot's itinerary in the traffic schedule is snapped onto the nav-graph vertices and drawn as
lanes and nodes (fallback: RMF's movement targets routed along the directed lanes). RMF auctions run in ~2 s;
task cards hold each stage briefly so allocation → bidding → winner can be followed (robots and routes are
never delayed).

### Operator commands
| Button | What is sent |
|---|---|
| Cancel task / Cancel all | `cancel_task_request` per active task (`/task_api_requests`) |
| All to docks | cancel all — every fleet has `finishing_request: charge`, so robots then drive to their docks |
| **E-STOP** (robot / global) | `robot_commission_request` (dispatch, direct tasks and idle behaviour **off**, queued tasks kept) + `interrupt_task_request` for its active task (RMF stops and holds the robot; the token is kept) + Nav2 cancel-all goals |
| Release | `resume_task_request` with that token + commission back on |

---

## 5. Features, screen by screen

* **Header** — system state, robots online, moving, active tasks, in auction, avg battery; *Live fleet* /
  *Demo*; **Fleet control** button; **RMF n/5** badge; *System*; *Developer*; Cancel all; All to docks;
  Global E-STOP.
* **Fleet control** window — per robot: Wi-Fi + IP, Zenoh link, battery, startup stages, its own Start/Stop;
  tick several and *Start N* / *Stop N*; "then start RMF"; RMF processes with *Start RMF* / *Stop RMF* and
  *Start <fleet> adapter* when a fleet's robots are up but its adapter is not.
* **Robots** panel — per robot: status, what it is doing, position on the graph, node progress, speed,
  battery; E-STOP; **Set pose · Nav goal · Cancel goal**; details (pose, voltage, topic rates).
* **Map** — robots (lit when online, ghosted when offline, ring while starting), RMF routes node by node,
  waypoints and lanes, task targets, manual goal arrows; pick locations for tasks; draw poses.
* **Tasks** panel — *New task* (Single / Multiple / Demo; from list or map; review before sending; warns
  when RMF or the fleet adapters are not running); tabs **Tasks** (cards, *Finished* switch, RMF log, Cancel),
  **Allocation** (auction + execution board), **Activity** (all RMF events); KPIs (generated, in flow,
  completed, failed, avg allocation, avg execution).
* **System** panel — the same robot/RMF controls with the full launcher output.
* **Developer** — live terminals: laptop (launcher, Zenoh router, schedule, dispatcher, each adapter, bridge)
  and per robot (router, bringup, Nav2, watchdog); 1/2/4 panes, filter, pause, colour-coded errors.

---

## 6. What changed compared to the earlier version

The earlier version (`main`, commit `aa3a3b0`) was a complete UI **running only on a built-in simulator**,
with the live connection described in `docs/RMF_INTEGRATION.md` as the next step. This branch connects it to
the real fleet and RMF and adds the operating tools.

| Area | Earlier (`main`) | Now (`feature/system-control`) |
|---|---|---|
| Data source | simulator only, started automatically | **live fleet by default**; simulator on demand (*Demo*) |
| Backend | none | `server/control-server.mjs` + `server/fleet_bridge.py` (ROS 2 over Zenoh) |
| Starting robots / RMF | terminals: `Fleet_Zenoh.sh`, 5 RMF commands | **one button**, per-robot stages, Wi-Fi/Zenoh checks, RMF in the same click, adapters for late robots |
| Robot data | simulated | real pose (TF), battery, speed, graph position, topic rates; offline/starting/online states |
| Robot motion on the map | simulated | time-stamped playback of the robots' TF: 7× less jitter, no freezes/back-jumps |
| Routes | shortest path in the simulator | **the itinerary RMF planned**, snapped to lanes and nodes, node progress |
| Task creation | one patrol through several stops | **Single / Multiple (N tasks) / Demo (wms_v2.py)**, list or map, same request format as `wms_v2.py`, paced + resend |
| Task lifecycle | simulated auction | real dispatcher answer, auction window, per-fleet bids (finish time), award, robot queue, execution, timeline, *waiting for traffic* |
| Allocation view | — | **Allocation** tab: live auction rows per AMR (WON / not won), execution & queues |
| RMF activity, KPIs | — | Activity feed, KPI tiles |
| Cancel / All to docks / E-STOP | simulator only | real: RMF cancel, finishing request, **software E-STOP via RMF interrupt + commission + Nav2 cancel** |
| Manual control | Developer panel (simulator) | per robot **Set pose / Nav goal / Cancel goal** on the live robots |
| Debugging | — | **Developer terminals**: every process's live output, robots over SSH |
| Fleet scripts, RMF fleet adapters | outside the repo | copied into `fleet/` and `fleet_adapters/` (see below) |

Also fixed on the way (found on the live fleet): only the limo fleet bidding because the hiwonder adapter was
never started; requests lost when > 10 are sent at once; the auction rule (earliest finish, not lowest cost);
the robot that really executes a task (assigned_to, not the expected robot); AMCL "100 %" at an unconverged
initial pose; header overlap; the robots' return-to-dock path not shown.

---

## 7. Repository layout — every file

```
.
├── README.md                     this file
├── LICENSE                       Apache-2.0
├── .gitignore / .editorconfig
├── docs/
│   ├── images/dashboard.png      screenshot above
│   ├── USER_GUIDE.md             operating the UI (written for the simulator version)
│   ├── ARCHITECTURE.md           UI layers, data models, simulator
│   ├── RMF_INTEGRATION.md        the original integration plan (now implemented — see §4)
│   └── fleet/                    the fleet's own documentation (copied from the hub laptop)
│       ├── FLEET_README.md            how the fleet is wired, every robot/RMF topic
│       ├── FLEET_KNOWLEDGE_BASE.md    history, design decisions, per-robot setup, open items
│       └── FMS_STARTUP_FOR_DASHBOARD.md  start order, zenoh0, RMF commands, topic tables
├── fleet/                        COPIES of the scripts the dashboard drives (reference / version control)
│   ├── launcher/
│   │   ├── Fleet_Zenoh.sh        start|stop|status robots: router → bringup → Nav2 → watchdog
│   │   ├── fleet_common.sh       robot inventory (MACs, users, containers, workspaces), SSH helper rsh,
│   │   │                         discover_ip — default passwords REPLACED by CHANGE_ME in this copy
│   │   ├── robust_zenohd.sh      laptop Zenoh router with auto-restart (block cap 1 s)
│   │   ├── Monitor_Network.sh    network/link reliability monitor (runs fleet_net_monitor.py)
│   │   └── fleet_zenoh/
│   │       ├── robot_zenoh.sh    runs ON each robot (copied there on every start): its router, bringup,
│   │       │                     Nav2, watchdog; logs <ws>/zenoh_logs/{router,hw,nav,watchdog}.log
│   │       └── fleet_net_monitor.py
│   ├── robot_side/
│   │   ├── rmf_watchdog.py       Hiwonder/TurtleBot: halts the robot if the fleet adapter heartbeat stops
│   │   └── rmf_watchdog_limo.py  Limo version
│   └── wms/wms_v2.py             the WMS task generator (17 demo patrols) the dashboard reproduces
├── fleet_adapters/               the Open-RMF fleet adapter packages (copies of ~/ros2_fleet/src) — see its README
│   ├── limo_rmf_fleet/           limo_fleet: fleet_adapter.py, RobotClientAPI.py, config, nav graph, robot_side
│   ├── hiwonder_rmf_fleet/       hiwonder_fleet: same structure
│   └── turtlebot_rmf_fleet/      turtlebot_fleet: same structure
└── dashboard/
    ├── README.md                 developer guide (UI structure, conventions)
    ├── package.json / package-lock.json / tsconfig.json / vite.config.ts (proxies /api → :8787) / index.html / .nvmrc
    ├── public/site/              map (caarlab_hall_edited.pgm/.yaml), RMF nav graph 0.yaml, site.json, README
    ├── scripts/update-site.sh    refresh public/site after the map or graph changes
    ├── server/
    │   ├── control-server.mjs    HTTP/SSE control server (§2, §10)
    │   └── fleet_bridge.py       ROS 2 bridge: telemetry, RMF task flow, task requests, E-STOP, manual control
    └── src/
        ├── main.tsx, App.tsx, styles.css
        ├── adapters/
        │   ├── FleetAdapter.ts            the backend interface
        │   ├── index.ts                   picks live (default) or mock (?source=mock)
        │   ├── live/LiveFleetAdapter.ts   live fleet: telemetry + RMF → robots, tasks, routes; commands
        │   └── mock/MockFleetAdapter.ts   simulator (also: site loader, robot specs)
        ├── core/  models.ts (data model) · graph.ts (lane routing) · site.ts (map/graph loaders) · wmsDemo.ts (fallback demo list)
        ├── state/ fleetStore.ts · uiStore.ts · systemStore.ts (control-server link, SSE) · hooks.ts · motion.ts (pose playback)
        └── components/
            ├── Header.tsx                         stats, Fleet control button, RMF badge, Demo, Developer
            ├── controls/GlobalControls.tsx        Cancel all, All to docks, Global E-STOP
            ├── fleet/FleetPanel.tsx               robot cards, live strip, Set pose / Nav goal / Cancel goal
            ├── map/  GlobalMap.tsx · MapLayers.tsx · AmrLayer.tsx (robots, routes) · DevLayer.tsx (pose arrows) · useCamera.ts
            ├── tasks/ TasksPanel.tsx · Composer.tsx (task generation) · AllocationBoard.tsx
            ├── system/ FleetDialog.tsx (fleet control) · SystemPanel.tsx · StageTrack.tsx · Terminals.tsx (Developer)
            ├── dev/DevPanel.tsx                   simulator developer panel
            └── common/ Confirm.tsx · StatusPill.tsx · Toasts.tsx
```

> The files in `fleet/` are **copies** for reference and versioning. The dashboard runs the live ones on the hub
> laptop: `~/Desktop/Fleet_Zenoh.sh` (+ `fleet_common.sh`, `robust_zenohd.sh`, `fleet_zenoh/robot_zenoh.sh`),
> `~/ros2_fleet/wms_v2.py`, the RMF fleet adapters in `~/ros2_fleet/src`. Robot passwords live only in
> `~/.limo_fleet_credentials` — never in the repo.

---

## 8. Setup and running

**Requirements (hub laptop `pop-os`, 192.168.0.140):** Ubuntu 22.04, ROS 2 Humble, rmw_zenoh (Zenoh 1.8.0),
the RMF workspace `~/ros2_fleet` built, the fleet scripts on the Desktop, `sshpass`, Node.js ≥ 20.19
(`.nvmrc` pins 24), robots on the Fleet Wi-Fi with NTP to the laptop.

```bash
cd ~/hetro-amr-fleet-management_system/dashboard
npm install            # once
npm run control        # terminal 1 — control server (robots, RMF, bridge)
npm run dev            # terminal 2 — the dashboard → http://localhost:5173
```
Neither terminal needs `zenoh0`; the server sets up the Zenoh environment itself. If a port is taken
(`address already in use`): `fuser -k 8787/tcp 5173/tcp` (Vite otherwise moves to 5174).

**Typical session:** *Start fleet* → tick robots (parked on their docks) → keep *then start RMF* → *Start* →
when robots show *Running* and the badge *RMF n/5* → *New task* → watch **Allocation** → when done:
*Fleet … on* → *Stop RMF* → *Stop*.

**Settings** (environment variables of `npm run control`): `FLEET_SCRIPT` (default `~/Desktop/Fleet_Zenoh.sh`),
`ROS2_FLEET` (`~/ros2_fleet`), `WMS_SCRIPT` (`~/ros2_fleet/wms_v2.py`), `LAPTOP_ROUTER_IP` (`192.168.0.140`),
`CONTROL_PORT` (8787), `CONTROL_ALLOW_LAN=1` (allow control from other PCs on the Wi-Fi).

---

## 9. Manual commands (without the dashboard)

```bash
# robots
cd ~/Desktop
./Fleet_Zenoh.sh start [--robots limo1,hiwonder1]   # laptop router + robots
./Fleet_Zenoh.sh status | stop | router-stop

# RMF — every terminal: zenoh0 first
zenoh0; ros2 run rmf_traffic_ros2 rmf_traffic_schedule
zenoh0; ros2 run rmf_task_ros2 rmf_task_dispatcher
zenoh0; cd ~/ros2_fleet && ros2 run limo_fleet_adapter fleet_adapter \
  -c src/limo_rmf_fleet/config/limo_fleet_config.yaml -n src/limo_rmf_fleet/nav_graph/0.yaml
#  …same for hiwonder_fleet_adapter / turtlebot_fleet_adapter (their config + nav_graph)

# tasks
zenoh0; python3 ~/ros2_fleet/wms_v2.py

# check
zenoh0; ros2 daemon stop; ros2 topic list | grep -E 'rmf|fleet|task'
```
More: [`docs/fleet/FMS_STARTUP_FOR_DASHBOARD.md`](docs/fleet/FMS_STARTUP_FOR_DASHBOARD.md).

---

## 10. Control-server API

| Method & path | Purpose |
|---|---|
| `GET /api/system/events` | SSE: `state` (robot stacks, launcher job, RMF processes), `telemetry`, `rmf` |
| `GET /api/system` · `/api/telemetry` · `/api/rmf` | the same, once |
| `GET /api/amr/reach` | per robot: on Wi-Fi (IP), Zenoh linked; laptop router up |
| `POST /api/amr/start` · `/stop` · `/status` `{robots}` | run `Fleet_Zenoh.sh` |
| `POST /api/fms/start` · `/stop` `{components}` | schedule, dispatcher, limo, hiwonder, turtlebot |
| `GET /api/wms/demo` | the demo task list read from `wms_v2.py` |
| `POST /api/tasks/submit` `{origin, tasks:[{prefix, places}]}` | generate tasks (wms mechanism) |
| `POST /api/tasks/cancel` `{task_ids}` | cancel tasks |
| `POST /api/estop` · `/api/estop/release` `{robots?}` | software E-STOP / release (all robots if empty) |
| `POST /api/robot/initialpose` · `/goal` `{robot,x,y,yaw}` · `/cancel_goal` `{robot}` | manual control (ROS map frame) |
| `GET /api/logs/sources` · `/api/logs/stream?source=…` | Developer terminals (SSE) |

POST and log streams: hub laptop only unless `CONTROL_ALLOW_LAN=1`.

---

## 11. Safety, limitations and known issues

* **E-STOP is a software stop** (RMF interrupt + Nav2 cancel), not a certified safety function. The robots'
  hardware stop and the robot-side RMF watchdog (halts a robot within 3 s of losing its fleet adapter) remain
  the primary safety layers. E-STOP state lives in the bridge: restarting `npm run control` during an E-STOP
  loses the resume tokens (release then cannot resume the interrupted task — cancel it instead).
* A **manual Nav2 goal** on a robot executing an RMF task replaces RMF's command; RMF may re-send its own.
  Once RMF has run and stopped, the robot's watchdog holds it still (manual goals then do not move it).
* An RMF fleet adapter registers only robots that are up **when it starts**; a robot started later needs its
  fleet's adapter restarted (*System* panel).
* RMF does **not** send robots home for low battery here (`recharge_threshold: 0`); low batteries make stacks
  drop out mid-run — charge them. The header shows *Attention* below 30 %.
* Robot positions on the map are the robots' TF (AMCL + odometry); the map image in `public/site` is the
  robots' map — keep it in sync (`npm run update-site`).
* E-STOP (pause mid-drive → resume), Cancel all and All to docks on a **moving** robot have not been tested
  on hardware yet (E-STOP/release verified on a parked robot).

---

## 12. How it was tested

* Live, 4 robots (limo1, limo2, hiwonder1, hiwonder2) + RMF from the dashboard in Chrome: one-click start
  with RMF, multiple-location and demo-task batches, auctions with both fleets bidding, execution along RMF
  routes, return to docks, stop.
* Task requests captured from `python3 wms_v2.py` and from the dashboard: same 17 messages, identical JSON,
  same request-id format and QoS.
* Dispatcher path on real RMF without robots (accepted → auction → no bid); 41-task batch against a dispatcher
  with RMF's `keep_last(10)` queue in an isolated ROS domain: 41/41 answered, resends recovered drops, no
  duplicates.
* Pose playback measured on jittered data; manual pose/goal messages captured in an isolated domain;
  E-STOP / release on a parked robot (RMF commission off → on).
* `npm run build` (type-check + production build) passes.

## License

[Apache License 2.0](LICENSE)
