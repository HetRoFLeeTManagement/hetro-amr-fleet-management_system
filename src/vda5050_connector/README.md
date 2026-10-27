> **Complete guide (architecture, every command, dashboard, maintenance, re-implementation):** `~/Desktop/Knowledge_Transfer_Claude_Chat/VDA5050_bridge/VDA5050_FLEET_COMPLETE_GUIDE.md`

# vda5050_connector — VDA 5050 over MQTT between the AMRs and the FMS (Open-RMF)

_Created 2026-10-08. The existing fleet (Zenoh routers, `Fleet_Zenoh.sh`, the four RMF fleet adapters, the
dashboard) is untouched._

**Status 2026-10-14:** laptop side **and robot side done and verified on real robots** (limo1, hiwonder1,
hiwonder2 in VDA 5050 mode: CycloneDDS localhost on the robot, MQTT to the laptop). turtlebot1 installed + deployed,
waiting for a charged battery. See "Live robot verification" at the end of this file.

Goal: **ROS stays inside each machine** — CycloneDDS restricted to 127.0.0.1, domain 0
([`dds/cyclonedds_localhost.xml`](dds/cyclonedds_localhost.xml); decided 2026-10-12 instead of keeping Zenoh local,
since no ROS traffic crosses machines any more). Everything that crosses Wi-Fi between a robot and the laptop is
**VDA 5050 JSON over MQTT**. The laptop keeps running Open-RMF and the dashboard.

Companion document: **[`TOPICS_AND_DATA_MAPPING.md`](TOPICS_AND_DATA_MAPPING.md)** — every topic RMF and the dashboard
need from each robot and send to it, with its exact name, and where it goes in VDA 5050.

---

## 0. Folder layout

```
vda5050_connector/
├── COLCON_IGNORE                  ← keeps the normal ~/ros2_fleet colcon build away from this tree (see §6)
├── README.md                      ← this file
├── TOPICS_AND_DATA_MAPPING.md     ← the topic/data tables
├── launcher -> ../../scripts/vda5050   ← link only: the run scripts moved to ~/ros2_fleet/scripts/vda5050 (2026-10-27)
│   ├── Fleet_VDA.sh                 laptop: deploy / start / stop / status / logs of the robots in VDA 5050 mode
│   ├── robot_vda.sh                 robot: bringup -> Nav2 -> watchdog -> VDA 5050 node (copied in by Fleet_VDA.sh)
│   ├── rmf_vda.sh                   laptop: Open-RMF (schedule, dispatcher, fleet adapters) on CycloneDDS localhost
│   ├── rmf_task_watch.py            laptop: follows every RMF task (dispatch -> start -> end), read-only
│   ├── wifi_watch.py                laptop: router / internet / robot ping, Wi-Fi signal + retries, MQTT load, read-only
│   └── fault_inject.sh              laptop: deliberate faults (freeze / crash / wifi-drop) - only on purpose
├── dumps/                         ← retired files (never deleted)
├── dds/                           ← OURS: local-only ROS 2
│   ├── cyclonedds_localhost.xml     CycloneDDS on loopback only (no Wi-Fi, no multicast), any domain id
│   └── env_localhost.sh             `source` it: Humble + CycloneDDS + that XML + domain 0 + this install space
├── build/ install/ log/           ← colcon output of OUR packages (built here, not in ~/ros2_fleet/install)
├── amr_side/                      ← what runs ON EACH ROBOT
│   ├── fleet_vda5050_robot/         OURS: robot-side VDA 5050 node (+ per-robot configs, fake stack, scan_match, tests)
│   ├── ros_amr_interop/             (git clone, InOrbit) VDA 5050 robot connector + ROS 2 messages
│   └── vda5050_adapter_examples/    (git clone, InOrbit) template + TurtleBot3 Python adapter for Nav2
├── laptop_side/                   ← what will run ON THE LAPTOP (next to Open-RMF)
│   ├── fleet_vda5050_bridge/        OURS: ROS 2 package - talker + listener (done), test tools, tests
│   ├── vda5050_core/                (git clone, ROS-Industrial) VDA 5050 master + client library, Python bindings
│   └── reference/                   ← read-only references, never built (own COLCON_IGNORE)
│       ├── rover_rmf/                 Open-RMF fleet adapter acting as a VDA 5050 master (Jazzy)
│       └── eiu-vda5050-support-open-rmf/   same idea, TurtleBot3 + Nav2 (Jazzy)
└── spec/
    └── VDA5050/                     (git clone) the official standard + JSON schemas, checked out at release/2.0.0
```

Our own code lives in new folders next to the clones (`dds/`, `laptop_side/fleet_vda5050_bridge/`, later
`amr_side/<robot package>/`) — **never inside the cloned repos**. Build ours with:
`cd ~/ros2_fleet/src/vda5050_connector && colcon build --base-paths laptop_side/fleet_vda5050_bridge amr_side/fleet_vda5050_robot --symlink-install`
(the robot package is built here for the laptop tests; on the robots `Fleet_VDA.sh deploy` builds it in `/root/vda5050_ws`).
Run-time logs of the laptop side: `~/ros2_fleet/log/vda_rmf/` (bridge, RMF, task watch, Wi-Fi watch).

---

## 1. What is MQTT, and what is a broker?

**MQTT** is a small publish/subscribe messaging protocol over TCP. It was designed for unreliable networks
(Wi-Fi, cellular) and small devices.

* Nobody talks to anybody directly. Every program is an **MQTT client** that opens **one TCP connection** to a
  central server called the **broker** (we will run **Mosquitto** on the laptop, port **1883**).
* A client **publishes** a message on a **topic** — a text path like `uagv/v2/AgileX/limo2/state`.
  The payload is just bytes; VDA 5050 puts **JSON** in it.
* A client **subscribes** to topics (wildcards allowed: `uagv/v2/+/+/state` = every robot's state).
  The broker forwards each published message to every subscriber of that topic.
* **QoS** per message: `0` = at most once (fire and forget), `1` = at least once (acknowledged, may duplicate),
  `2` = exactly once. VDA 5050 uses 0 for everything except `connection` (1).
* **Retained** message: the broker keeps the last message of a topic and hands it to anyone who subscribes later
  (like a ROS "latched"/transient-local topic).
* **Keep-alive**: client and broker ping each other; if the pings stop, the broker declares the client dead.
* **Last Will (LWT)**: when connecting, a client deposits a "will" message at the broker. If the client vanishes
  without saying goodbye (power off, Wi-Fi gone), the **broker publishes the will for it**. VDA 5050 uses this to
  announce `CONNECTIONBROKEN`.

Compared with what we have now: Zenoh also links routers over TCP, but it carries the full ROS graph (TF, scans,
Nav2 actions, services). MQTT here carries only a handful of small JSON messages per robot, and it has no ROS
clock dependency (Zenoh's HLC drops data with >500 ms clock skew; MQTT does not care).

---

## 2. How VDA 5050 works

**VDA 5050** (German Association of the Automotive Industry) is an open standard for the interface between
**driverless vehicles (AGV/AMR)** and a **master control** (the fleet manager). It defines *which* JSON messages are
exchanged over MQTT, *what they mean* and *how the vehicle must behave*. Versions: 1.1, **2.0.0 (what every ROS tool
we found implements — our target)**, 2.1.0, and 3.0.0 (current `main` of the spec repo).

### 2.1 Roles
* **Master control** = our laptop. In our design it is **Open-RMF + a bridge**: RMF decides who drives where; the
  bridge turns those decisions into VDA 5050 orders.
* **AGV** = each robot. It executes orders with its own navigation (Nav2) and reports back.

### 2.2 Topics (all under `interfaceName/majorVersion/manufacturer/serialNumber/…`, e.g. `uagv/v2/AgileX/limo2/…`)

| Topic | Direction | QoS / retained | Content |
|---|---|---|---|
| `order` | master → AGV | 0 | a route: **nodes** (points, with x/y/theta/mapId) joined by **edges**, plus **actions** on nodes/edges |
| `instantActions` | master → AGV | 0 | actions to do *now*, outside any order: `cancelOrder`, `startPause`/`stopPause`, `initPosition`, `stateRequest`, `factsheetRequest`, … |
| `state` | AGV → master | 0 | the **one** status message: position, battery, which nodes/edges are still to go, `lastNodeId`, action states, errors, loads, `driving`, `paused`, … Sent **on every relevant event and at least every 30 s** |
| `visualization` | AGV → master | 0 | position + velocity only, at a higher rate (for maps/displays) |
| `connection` | AGV → master | **1, retained** | `ONLINE` / `OFFLINE` / `CONNECTIONBROKEN` (the last one is the AGV's Last Will) |
| `factsheet` | AGV → master | 0 | the AGV's capabilities: size, speed limits, supported actions, protocol limits |

Every message carries a header: `headerId` (counter per topic), `timestamp` (ISO 8601 UTC), `version`,
`manufacturer`, `serialNumber`.

### 2.3 Orders: nodes, edges, base and horizon
```
 node(seq 0) ──edge(seq 1)──► node(seq 2) ──edge(seq 3)──► node(seq 4) ──edge(seq 5)──► node(seq 6)
 └──────────────── released = "base" (may drive) ─────────┘ └──── not released = "horizon" (preview) ───┘
```
* Nodes and edges share one `sequenceId` counter (nodes even, edges odd).
* **Released** elements are the **base** — the AGV may drive them. Unreleased ones are the **horizon** — a preview
  the AGV must not drive yet. The master **extends the base** by re-sending the same `orderId` with a higher
  `orderUpdateId` ("order update"/"stitching").
* The first node of an order must be where the AGV already is (within `allowedDeviationXY/Theta`).
* The AGV reports progress in `state`: `nodeStates`/`edgeStates` = what is still to do; `lastNodeId` /
  `lastNodeSequenceId` = the last node reached. **Order finished** = no node/edge states left and `lastNodeId` is
  the final node.
* **Actions** have a `blockingType`: `HARD` (AGV stands still and nothing else runs), `SOFT` (AGV stands still,
  other actions may run), `NONE` (may run while driving). Their progress is in `state.actionStates`
  (`WAITING → INITIALIZING → RUNNING → FINISHED / FAILED`).
* Predefined actions we care about: **`pick` / `drop`** (load handling — node or edge only, **not** instant),
  **`initPosition`** (re-localize), **`cancelOrder`**, **`startPause` / `stopPause`**, `startCharging` /
  `stopCharging`, `finePositioning` (precise docking — interesting for the pallet-docking work).

### 2.4 Important behaviour rules for us
* **Link loss:** VDA 5050 §6.2 says an AGV that loses the broker **keeps its order and drives on up to the last
  released node**. Our fleet rule is "no blind driving" (robot `rmf_watchdog.py` halts 3 s after the RMF heartbeat
  stops). Our design therefore (a) releases **only the current RMF leg** (RMF's EasyFullControl hands out one
  destination at a time anyway) and (b) keeps a **heartbeat outside the VDA namespace** that feeds the existing
  robot watchdog — see `TOPICS_AND_DATA_MAPPING.md` §4.
* `information[]` in `state` is "for visualization or debugging only — must not be used for logic in master
  control". So anything RMF decides on (localization quality, load) must travel in **standard** fields
  (`agvPosition.localizationScore`, `loads`, `actionStates`), not in `information`.

---

## 3. Planned architecture (to be confirmed before any adapter is written)

```
 ROBOT (e.g. limo2)                                                      LAPTOP 192.168.0.140
 ─────────────────────────────────────────────                          ──────────────────────────────────────────────
 Nav2, AMCL, drivers, jack_server, rmf_watchdog                           Open-RMF: traffic schedule, dispatcher,
   │  (CycloneDDS on 127.0.0.1, domain 0 - never leaves the robot)          4 fleet adapters (unchanged), dashboard
   │                                                                       │  (CycloneDDS on 127.0.0.1, domain 0)
 [AMR side] VDA 5050 robot connector                                       │
   • reads local topics (TF, amcl_pose, battery, odom, jack_state)        [laptop side] VDA 5050 bridge (master)
   • wraps them into state / visualization JSON          MQTT/TCP           • unwraps state/visualization into the SAME
   • executes order / instantActions with local Nav2,  ◄──────────────►       ROS topic names RMF + dashboard use today
     jack services, /initialpose                        Mosquitto :1883     • turns Nav2 goals / cancels / jack calls
   • relays the FMS heartbeat to /rmf_fleet_heartbeat   (on the laptop)       from RMF into order / instantActions JSON
```

**Recommended first design — "transparent mirror":** the laptop bridge re-creates, on the laptop's *local* ROS
graph, exactly the topics, action servers and services that the RMF adapters and the dashboard use today
(`/limo2/amcl_pose`, TF `map → limo2_base_footprint`, `/limo2_status`, `/limo2/navigate_to_pose`, `/limo2/jack_up`, …).
Then the four proven fleet adapters, `payload_handler.py` and the dashboard keep working **without changes**, and
robots can be moved to VDA 5050 one at a time. A later "native" option is to make each `RobotClientAPI.py` talk
MQTT directly (cleaner, needed if we ever add a third-party VDA 5050 robot). Both options use the same robot side.

---

## 4. The cloned repositories — what each does and how we use it

| Folder | Upstream / pinned commit | License | ROS 2 Humble | What it is | How we use it |
|---|---|---|---|---|---|
| `amr_side/ros_amr_interop` | [inorbit-ai/ros_amr_interop](https://github.com/inorbit-ai/ros_amr_interop), branch **`humble-devel`**, `ad0674d` (2026-08-28) | BSD-3 | yes, source build (no Humble binary on the ROS index) | 5 packages, see below | **robot side: base of the connector** |
| `amr_side/vda5050_adapter_examples` | [inorbit-ai/vda5050_adapter_examples](https://github.com/inorbit-ai/vda5050_adapter_examples), `humble-devel`, `a7ad9a7` (2022-12-22) | BSD-3 | written for Galactic/Humble | C++ template adapter + **Python TurtleBot3 adapter** (Nav2 `navigate_to_pose`, `initPosition`) + Docker sim with Mosquitto | **template for our robot adapters**; its Docker sim = first safe test |
| `laptop_side/vda5050_core` | [ros-industrial/vda5050_core](https://github.com/ros-industrial/vda5050_core), `main`, `8c16ee9` = **0.1.0rc2** (2026-09-11) | Apache-2.0 | yes (Humble/Jazzy; framework-independent) | C++17 library: **master API** (onboard AGVs, send/stitch orders, instant actions, track completion, heartbeat timeouts) + **client API** + JSON validation, Paho MQTT, **pybind11 Python bindings** | candidate engine for the **laptop bridge** (master side). Master API is marked *experimental*. Its `docs/rmf-migration.md` *replaces* RMF with a VDA client — **not** our case |
| `laptop_side/reference/rover_rmf` | [RaduPotlog/rover_rmf](https://github.com/RaduPotlog/rover_rmf), `18a538b` (2026-10-07) | Apache-2.0 | no (Jazzy) | Open-RMF EasyFullControl adapter **as VDA 5050 master** over MQTT; robot runs rmw_zenoh. Clean layering (domain / application / infrastructure), command tracker, replan back-off, stall watchdog, unit tests | **design reference** for the laptop bridge (completion logic, cancel-then-new-order, connection handling) |
| `laptop_side/reference/eiu-vda5050-support-open-rmf` | [NhatTran-97/eiu-vda5050-support-open-rmf](https://github.com/NhatTran-97/eiu-vda5050-support-open-rmf), shallow, `37d6619` (2026-09-27) | **none stated** — read only, do not copy code | no (Jazzy) | RMF full-control + easy-full-control VDA 5050 fleet adapters, a robot-side client adapter + TB3/Nav2 bridge, own `vda5050_msgs`, fleet UI | second **design reference**. ⚠ contains a package also named `vda5050_msgs` |
| `spec/VDA5050` | [VDA5050/VDA5050](https://github.com/VDA5050/VDA5050), shallow, checked out **`release/2.0.0`** (`9c45639`); other versions are branches (`release/2.1.0`, `release/3.0.0`, `main` = 3.0) | no license file on the 2.0.0 branch (published VDA standard; read-only use) | — | the standard (`VDA5050_EN_V1.md` = v2.0.0 text) + **JSON schemas** for every message | the rulebook; schemas for validating our JSON |

### Inside `amr_side/ros_amr_interop`
| Package | Role | Use? |
|---|---|---|
| `vda5050_msgs` | VDA 5050 v2.0 messages as ROS 2 `.msg` (Order, OrderState, InstantActions, Visualization, Connection, Factsheet, …) | **yes** |
| `vda5050_serializer` | ROS message ⇄ JSON (camelCase ⇄ snake_case) helpers | **yes** |
| `vda5050_connector` | robot-side nodes: **`mqtt_bridge`** (paho MQTT ⇄ local ROS topics `/uagv/v1/<mfr>/<sn>/…`), **`controller`** (VDA 5050 order/instant-action state machine, publishes state/visualization/connection), and the **adapter** interface our robot code must implement: action `nav_to_node` (or `nav_through_nodes`), action `vda_action`, services `get_state`, `supported_actions` under `/vda5050/<mfr>/<robot>/adapter/…`. Adapter can be C++ plugins or one Python node (as in the TB3 example) | **yes** |
| `rmf_inorbit_fleet_adapter` | RMF adapter for InOrbit's **cloud REST API** (not VDA 5050) | no |
| `massrobotics_amr_sender_py` | MassRobotics interop standard (different standard) | no |

### Known gaps found while reading the code (to fix in our layer or patch later)
1. Order validation and the "first node within deviation" check are placeholders (always accept).
2. JSON field naming: ROS field `informations` is serialized as **`informations`**; the 2.0.0 schema says **`information`**.
3. `connection` messages are published **without QoS 1 / retain** (only the Last Will has them).
4. MQTT keep-alive is paho's default **60 s** (spec suggests ~15 s) → a dead robot link is noticed late.
5. `factsheet` is generated but `mqtt_bridge` never forwards it to MQTT.
6. A failed navigation raises a FATAL error; the order then waits for a `cancelOrder`.
7. The controller blocks at start-up until the adapter's actions/services exist.
8. Written against the **paho-mqtt 1.x API** — use Ubuntu 22.04's apt `python3-paho-mqtt` (1.5/1.6), not pip 2.x.
9. Local ROS topic names always contain `v1` (`/uagv/v1/…`) even for protocol 2.0 — cosmetic.
10. Default rates: `state` every 5 s, `visualization` every 1 s (both parameters; we will raise them).

### Other implementations looked at and NOT cloned
* NVIDIA **isaac_ros_cloud_control** (Mission Client): VDA 5050 robot client with Nav2, but tied to the Isaac ROS
  release cycle and NVIDIA Mission Dispatch as master; heavy for our Pis.
* **libVDA5050++** (Open Logistics Foundation): solid C++ AGV-side library, no ROS 2 binding.

---

## 5. Dependencies we will need (not installed yet)
| Where | What | Source |
|---|---|---|
| laptop | Mosquitto broker + `mosquitto_pub/sub` | apt `mosquitto mosquitto-clients` |
| laptop + robots | `python3-paho-mqtt` 1.x | apt (laptop already has 1.5.1) |
| laptop (only if we use `vda5050_core`) | `libpaho-mqttpp-dev` 1.2.0, `libpaho-mqtt-dev`, `nlohmann-json3-dev` 3.10, `libfmt-dev` 8, `pybind11-dev` 2.9 | all in Ubuntu 22.04 apt — **build not yet tested** |
| robots | build `vda5050_msgs`, `vda5050_serializer`, `vda5050_connector` + our adapter in each robot workspace (limo1 container, limo2 bare metal, hiwonder containers, turtlebot container) | from `amr_side/` |

---

## 6. Build safety (read before running colcon)
* `vda5050_connector/COLCON_IGNORE` makes `colcon build` in `~/ros2_fleet` skip this whole tree, so the normal
  fleet build is not affected. Without it, colcon would fail: **`vda5050_msgs` exists twice** (InOrbit and eiu).
* When we start building, the plan is: delete only the top `COLCON_IGNORE`, keep
  `laptop_side/reference/COLCON_IGNORE`, add `COLCON_IGNORE` to `ros_amr_interop/rmf_inorbit_fleet_adapter` and
  `massrobotics_amr_sender_py`, and always use `colcon build --packages-select …`.

## 7. Next steps (each waits for the user's OK)
1. Sandbox test without robots: Mosquitto on the laptop + InOrbit's TB3 Docker sim, watch `mosquitto_sub -t 'uagv/#' -v`.
2. Write the **robot-side adapter** (one Python node per robot type) and the **laptop bridge**, per `TOPICS_AND_DATA_MAPPING.md`.
3. Pilot on one robot (limo1 or hiwonder1) with its current Zenoh link still up and the bridge under the `/vda`
   prefix; compare VDA data with the real topics. Then switch that robot to CycloneDDS localhost-only
   (robot ROS config: done by the user or on the user's explicit instruction only).
4. limo2 with `pick`/`drop`; then Hiwonders, TurtleBot; then retire the Zenoh link to the laptop.

Done so far: step 1 replaced by an own test bench (`laptop_side/fleet_vda5050_bridge`: fake robots + fake RMF,
2026-10-12); step 2 laptop talker + listener done (incl. real-RMF loop test), robot side open.


---

## Live robot verification (2026-10-14)

Robots: limo1, hiwonder1, hiwonder2 (turtlebot1 charging; limo2 not touched - in use). Laptop on the Fleet Wi-Fi
(192.168.0.140), Mosquitto listening on 0.0.0.0:1883. Installed on each robot container: `python3-paho-mqtt` 1.5.1
(+ `ros-humble-rmw-cyclonedds-cpp` on turtlebot1). Robot stacks started with `scripts/vda5050/Fleet_VDA.sh` (CycloneDDS
localhost, 0 Zenoh routers).

| Check | Result |
|---|---|
| Plain MQTT round trip robot → broker → robot | 20/20 each, median 10–20 ms |
| Link probe 60 s (CycloneDDS mode), per robot | visualization 5.0 Hz (max gap ≤ 0.30 s), state 2.0 Hz, **0 lost / 0 duplicate / 0 schema-invalid**, command round trip 60/60 (median 20–60 ms, max ≤ 83 ms), ≈ 5.3 KB/s |
| Native robot data vs data via VDA 5050 (cross_check, Zenoh session, 4 robots, 145 samples each) | pose 0.00 cm, yaw ≤ 0.02°, AMCL cov[0] equal, battery equal to the robot's own value of the last sampling window; moving robot ≤ 2.9 cm (one 0.2 s visualization period) |
| initPosition (instantActions) | FINISHED on all robots, AMCL re-initialised at the sent pose |
| Short straight goals (0.2–0.4 m) through talker → order → robot side → Nav2 | SUCCEEDED, 1.3–2.1 s end to end; order accepted on the robot 12 ms after sending; result to RMF 29 ms after arrival |
| cancelOrder while driving | CANCELED, robot stopped, cancel FINISHED 7.5 ms after the stop |
| Last Will | robot node killed → broker published CONNECTIONBROKEN at once; restart → ONLINE; clean stop → OFFLINE. Real Wi-Fi drop of limo1: listener OFFLINE after 3.9 s, Last Will ~9 s |
| Heartbeat relay → `rmf_watchdog.py` (hiwonder1) | heartbeat on: no halt; stopped > 3 s: **zero cmd_vel at 20.2 Hz** (robot held); back: released |
| **Open-RMF end to end** (schedule + dispatcher + `limo1_fleet_adapter` + `hiwonder_fleet_adapter`, unchanged, started with `scripts/vda5050/rmf_vda.sh` on CycloneDDS localhost) | `Registered 1/1` (limo1) and `2/2` (hiwonder1, hiwonder2); the real RMF heartbeat, relayed over MQTT, released both Hiwonder watchdogs. One patrol to waypoint `1` per robot (dispatched as `robot_task_request`), then RMF's own return to the charger: limo1 9 legs, hiwonder1 12, hiwonder2 14 (heading kept at −90°), **all SUCCEEDED, 0 warnings / errors / MQTT drops**, every robot back on its dock |
| **wms_v2.py fleet runs** (17 patrol tasks, RMF assigns; limo1, hiwonder1, hiwonder2, turtlebot1) | run 1: 17/17, 0 failed legs. Runs 2–4 with faults injected, see below: 17/17 each; run 4 (all fixes in) with **no manual help** |
| Fault: FMS frozen 8 s (bridge SIGSTOP) | all 4 watchdogs: heartbeat lost after 3.0–3.1 s → Nav2 cancelled, robot held; released ≤ 50 ms after the bridge resumed; legs retried, tasks finished |
| Fault: FMS crash (bridge kill -9, restarted 15 s later) | robots held after 3 s, released 1.7 s after the restart; adapters detect the lost goals (no feedback 15 s) and re-send / replan (fix L1) |
| Fault: robot Wi-Fi off 12 s (limo1 `wlan0` down) | robot held after 3.1 s, OFFLINE on the laptop after 3.8 s, Last Will after ~10 s, MQTT back by itself; rejected goals retried / replanned until it was back (fix L2), task finished |
| Real 2.4 GHz outage (run 4, ≈ 2 min) | hiwonder2 + turtlebot1 (the two robots on 2.4 GHz) 30–58 % ping loss, up to 7 s round trip, while router, internet and the 5 GHz robots stayed at 0 % / ~10 ms: both robots held and resumed repeatedly, tasks finished |
| Internet / KLE uplink | nothing in the fleet uses it: robots sync time from the laptop (chrony `local stratum 10`), MQTT / ROS by IP on the LAN, router is NAT (uplink 10.4.0.1) |
| Unit tests | laptop 44/44, robot side 15/15; e2e_talker 18/18, e2e_robot 16/16 (incl. RMF-style goal replacement after 20 ms and same-goal re-send) |

Upstream check (2026-10-14): InOrbit ros_amr_interop, vda5050_adapter_examples, ROS-Industrial vda5050_core (still
0.1.0rc2) and the VDA 5050 2.0.0 spec branch have no newer commits (the 2.0.0 `state.schema` trailing comma is still
there - our loader stays tolerant). rover_rmf / eiu changed only UI/scripts. paho-mqtt 1.5.1 → 1.6.x fixes are MQTT v5
only (we use v3.1.1) - no upgrade needed.

Known items: turtlebot1 `turtlebot3_ros` cannot reach the OpenCR on a flat battery ("Failed connection with Devices");
watchdog INFO lines may not appear in its log (ROS C-level log buffering) - its behaviour was verified directly;
`factsheet` not published yet (needs real robot dimensions / limits).
Fixed 2026-10-14 after the first wms run (one failed leg each time RMF replaced a goal):
(1) laptop `talker.py` waits until the robot reports the order it was just sent before deciding it is idle, and keeps a
running order when RMF re-sends the same goal; (2) robot `agv.py` reports cancelOrder FINISHED only after Nav2 really
ended the goal (Nav2 `terminate_all()` aborts a goal arriving during a cancel), and reports a goal cancelled by the
watchdog as FATAL instead of waiting forever; (3) RMF adapters (limo1, limo2, hiwonder, turtlebot `RobotClientAPI.py`,
backups in `~/ros2_fleet/dumps/rmf_adapters_20261014_lost_goal/`): L1 = a running goal without feedback for 15 s is
handled as ABORTED (server died with it), L2 = a REJECTED goal is handled as ABORTED (R1 retries, then G2 replan).
Wi-Fi: hiwonder2 and turtlebot1 join the router's 2.4 GHz band (54 Mbit/s), limo1 / hiwonder1 5 GHz; all robots have
Wi-Fi power save on (laptop off). The 2.4 GHz band had a ~2 min outage during run 4 - see recommendation in the KT notes.
RMF observations (unchanged from the Zenoh setup, not caused by the bridge): RMF takes the final heading from the lane
direction, so robots arrive on the dock facing ≈ 0° (the dock is 180°); the Hiwonders stop 21–24 cm short of the dock
point because of their Nav2 `xy_goal_tolerance: 0.2`; `/fleet_states` shows RMF's graph-snapped location, not the
AMCL pose; "Requesting new schedule update because update timed out" is also in the old Zenoh-era logs.
