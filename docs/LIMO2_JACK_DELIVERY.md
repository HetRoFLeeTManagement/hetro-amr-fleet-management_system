# limo2 screw-jack delivery — ESP32 jack → limo2 → Open-RMF → dashboard

_Built and verified live 2026-10-06 … 2026-10-08 on the hub laptop `pop-os` (192.168.0.140) and limo2
(AgileX Limo Pro, Jetson JP6, 192.168.0.141). Several full deliveries ran end to end from the dashboard._

This document explains, layer by layer, how a **pick-and-place delivery** works in the fleet:

1. [The mechanism: ESP32 + BTS7960 + screw jack](#1-the-mechanism-esp32--bts7960--screw-jack)
2. [limo2 side: jack server, saved state, tools](#2-limo2-side-jack-server-saved-state-tools)
3. [The fleet split: limo1_fleet and limo2_fleet](#3-the-fleet-split-limo1_fleet-and-limo2_fleet)
4. [The limo2 fleet adapter: capability, RobotClientAPI, payload handler](#4-the-limo2-fleet-adapter-capability-robotclientapi-payload-handler)
5. [How a delivery runs through RMF, step by step](#5-how-a-delivery-runs-through-rmf-step-by-step)
6. [Dashboard: the Delivery panel](#6-dashboard-the-delivery-panel)
7. [Launch, operate, recover](#7-launch-operate-recover)
8. [Safety rules and lessons learned](#8-safety-rules-and-lessons-learned)
9. [Adding another delivery robot / item type](#9-adding-another-delivery-robot--item-type)
10. [File map and open items](#10-file-map-and-open-items)

```
 Dashboard (Delivery panel)                        laptop 192.168.0.140
   │  pick-up WP, drop-off WP, payload "pallet"
   ▼
 control-server.mjs ──► fleet_bridge.py ──► /task_api_requests  (RMF delivery request)
                                               │
                     rmf_task_dispatcher ◄─────┘  auction: only fleets that can carry "pallet" bid
                                               │
                     limo2_fleet adapter  ◄────┘  wins (payload_capability.py)
                       │  Nav2 legs to pick-up WP  ──────────────────────────────┐
                       │  RMF publishes /dispenser_requests (LOAD)               │ Zenoh
                       │  payload_handler.py → /limo2/jack_up (std_srvs/Trigger) │ router↔router
                       ▼                                                         ▼
                                                     limo2 Jetson: jack_server.py ─ jack_state file
                                                       │ USB serial 115200 (CP2102)
                                                     ESP32 firmware ── PWM ──► BTS7960 ──► Johnson motor ──► screw jack
```

---

## 1. The mechanism: ESP32 + BTS7960 + screw jack

### Why an ESP32 over USB serial (and not micro-ROS)
micro-ROS needs an XRCE-DDS agent; the fleet runs **rmw_zenoh only** (no DDS). So the ESP32 is a plain
serial device: the Jetson sends text lines over USB, the ESP32 does PWM, timing and limits itself. A hung or
disconnected Jetson can therefore never leave the motor running — every timed move ends on the ESP32.

### Wiring (ESP32 DevKit pins D2 / D4 / D18 / D19)

| BTS7960 (IBT-2) | ESP32 / supply | Notes |
|---|---|---|
| RPWM | **GPIO18** | PWM, **CW = jack UP** |
| LPWM | **GPIO19** | PWM, **CCW = jack DOWN** |
| R_EN | **GPIO2** | enable; pulled LOW during boot → bridge off while the ESP32 boots/flashes (GPIO2 = on-board LED: LED on = driver enabled) |
| L_EN | **GPIO4** | enable; pulled LOW during boot |
| VCC | ESP32 **3V3** | logic supply = ESP32 logic level, no level shifter |
| GND | ESP32 **GND** | **common ground (required)** |
| R_IS / L_IS | not connected | current sense, optional later |
| B+ / B− | motor supply (12 V) **through a fuse** | never from the ESP32 |
| M+ / M− | Johnson motor | swap if CW moves the jack down |

If uploading fails with *"wrong boot mode"*: unplug the D2 wire or hold BOOT while uploading.

### Firmware — `limo2_fleet/esp32_jack/esp32_jack_firmware/esp32_jack_firmware.ino` (v2)
Text protocol, 115200 8N1, one command per line:

| Command | Reply | Meaning |
|---|---|---|
| `PING` | `PONG` | link check |
| `CW <ms> [duty%]` / `CCW <ms> [duty%]` | `OK CW <ms> <duty>` … `DONE CW` | timed run (`UP`/`DOWN` are aliases); `ms=0` = until `STOP` |
| `SPEED <duty%>` | `OK SPEED n` | change PWM of the running / next move |
| `STOP` | `DONE STOPPED` (or `OK IDLE`) | stop now |
| `STATUS` | `STATUS <IDLE|CW|CCW> duty=n jack=<UNKNOWN|RAISED|LOWERED> remaining_ms=n` | what the ESP32 is doing |
| (boot) | `READY esp32_jack v2` | banner |

Built-in safety: 20 kHz PWM, 200 ms soft start (Johnson inrush), **10 s hard cap** on any move, 150 ms dead
time before reversing, a new move is refused while one runs, the bridge is disabled whenever idle.
Most ESP32 boards **reboot when the USB port is opened** (`POWERON_RESET`) — the host waits for `READY`.

**The one full sequence** (measured on limo2, 2026-10-06): **UP = CW 3.5 s @ 60 %**, **DOWN = CCW 3.3 s @ 60 %**.

Flash (from the laptop, ESP32 core 3.3.x installed in `arduino-cli`):
```bash
arduino-cli compile --fqbn esp32:esp32:esp32 limo2_fleet/esp32_jack/esp32_jack_firmware
arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 limo2_fleet/esp32_jack/esp32_jack_firmware
```

### USB on limo2: the lidar uses the same chip
The ESP32 board and the TG30 lidar both use a **CP2102 (10c4:ea60, serial "0001")**. The stock rule
`/etc/udev/rules.d/ydlidar.rules` gave `/dev/ydlidar` to *any* CP2102 — once the ESP32 was plugged in,
`/dev/ydlidar` pointed at the ESP32. Fix (done on limo2, backup `ydlidar.rules.bak_pre_esp32_20261006`):
`KERNELS=="1-2.4"` was added, so `/dev/ydlidar` is only the lidar on its fixed USB socket. The ESP32 may use
any other socket; the jack scripts auto-detect it as "the CP2102 that is not on 1-2.4" and **refuse to open
the lidar's port**. Plug the ESP32 in **before** the robot stack starts (hot-plugging once reset the shared hub).

---

## 2. limo2 side: jack server, saved state, tools

Everything lives in **`~/esp32_jack/`** on limo2 (source of truth in the repo: `ros2_fleet/src/limo2_fleet/esp32_jack/`).

| File | Role |
|---|---|
| `jack_serial.py` | `Esp32Jack` serial driver + CLI. Own line buffer (pyserial's `readline()` returned partial lines and lost replies). `move()` never decides on one missing line: a lost `OK`/`DONE` is resolved by asking `STATUS` |
| `jack_state.py` | **The saved jack position** + history log + single-owner lock + the rule-checked `run_sequence()` |
| `jack_server.py` | ROS 2 node (rmw_zenoh client of limo2's own router): the services RMF uses |
| `jack_ctl.py` | `status`, `set-state 0|1`, `history [n]` — no motor access |
| `jack_rezero.py` | manual re-zero: **hold ↓/↑** to move at 60 %, release to stop, Ctrl+C → "fully DOWN?" → state 0 |
| `jack_teleop.py` | free keyboard driving (testing only; sets state UNKNOWN) |
| `start_jack_server.sh` | restart only the jack server (same env as `robot_zenoh.sh`) |

### The saved state — why it exists
The jack is **timed, with no limit switches**. A second UP (or a DOWN from the bottom) drives the screw into its
end stop and breaks it. The only thing that knows where the jack is, is the record of the last **complete** move:

```
~/esp32_jack/jack_state          one line:  0 = DOWN   1 = UP   MOVING_UP / MOVING_DOWN   UNKNOWN
~/esp32_jack/jack_history.log    one line per event (start / done / refused / failed / set / rezero)
~/esp32_jack/jack.lock           flock: only one program drives the ESP32 at a time
```

Rules (enforced in `jack_state.run_sequence`, used by the server and the CLI):
* **UP only from `0`, DOWN only from `1`** — anything else is refused and logged.
* `MOVING_*` is written **before** the motor starts, `0`/`1` only **after** the ESP32 says `DONE`.
  A crash or power loss mid-move leaves `MOVING_*` → turned into `UNKNOWN` at the next start.
* Any incomplete or manual move → `UNKNOWN`. `UNKNOWN` blocks every automatic move until a human looks at the
  jack and runs `jack_rezero.py` (or `jack_ctl.py set-state 0|1`).
* Writes are atomic (temp file + fsync + rename) — never a half-written state.

Example history:
```
2026-10-08 01:51:11  UP start      state=0->MOVING_UP    src=ros_service  cmd=CW 3.5s 60%
2026-10-08 01:51:14  UP done       state=1               src=ros_service  took=3.51s
2026-10-08 01:51:22  DOWN start    state=1->MOVING_DOWN  src=ros_service  cmd=CCW 3.3s 60%
2026-10-08 01:51:25  DOWN done     state=0               src=ros_service  took=3.32s
```

### `jack_server.py` — what RMF talks to
| Interface | Type | Meaning |
|---|---|---|
| `/limo2/jack_up` | `std_srvs/Trigger` | full UP sequence (CW 3.5 s @ 60 %) |
| `/limo2/jack_down` | `std_srvs/Trigger` | full DOWN sequence (CCW 3.3 s @ 60 %) |
| `/limo2/jack_state` | `std_msgs/String`, RELIABLE + TRANSIENT_LOCAL, 1 Hz + on change | `0` `1` `MOVING_UP` `MOVING_DOWN` `UNKNOWN` `OFFLINE` |

* Standard types only → **limo2 needs no RMF packages**.
* Keeps the serial port open for its whole life (opening = ESP32 reboot) and holds `jack.lock`
  (`jack_serial.py` / `jack_teleop.py` are refused while it runs).
* **Refuses to move while the robot is moving** (`/limo2/odom`): it waits up to **3 s** for the robot to settle
  first — RMF asks for the load the instant the last leg ends, while the robot is still braking.
* Idle health ping every 5 s; the link counts as lost only after 3 missed PONGs in a row.

### How it is started automatically
`Fleet_Zenoh.sh` has a per-robot `ZPAYLOAD` entry (only limo2):
```bash
declare -A ZPAYLOAD=( [limo2]=/home/agilex/esp32_jack/jack_server.py )
```
`robot_zenoh.sh start` runs it after the RMF watchdog as step **`+ payload server`** (log
`~/agilex_ws/zenoh_logs/payload.log`); `stop` stops it with the rest of the stack (`jack_server` is in the
process list). A failing jack server does **not** fail the robot — navigation and patrols still work; the
adapter simply stops bidding for deliveries.

---

## 3. The fleet split: limo1_fleet and limo2_fleet

RMF decides task capabilities **per fleet, not per robot** (`task_capabilities` is read only at fleet level;
per-robot keys are silently ignored). With both Limos in one fleet, limo1 (no mechanism) could win a delivery.
So each Limo got its own fleet — the model is **one fleet per mechanism class**:

| Fleet | Robots | Package (`~/ros2_fleet/src/…`) | Tasks |
|---|---|---|---|
| `limo1_fleet` | limo1 | `limo1_fleet/limo1_fleet_adapter` | patrol (`delivery: false`) |
| `limo2_fleet` | limo2 | `limo2_fleet/limo2_fleet_adapter` | patrol + **delivery (pallet)** |
| `hiwonder1_fleet` | hiwonder1 | `hiwonder1_fleet/hiwonder1_fleet_adapter` | patrol (`delivery: false`) |
| `hiwonder2_fleet` | hiwonder2 | `hiwonder2_fleet/hiwonder2_fleet_adapter` | patrol (`delivery: false`) |
| `turtlebot1_fleet` | turtlebot1 | `turtlebot1_fleet/turtlebot1_fleet_adapter` | patrol (`delivery: false`) |

* Both Limo adapters are copies of the old `limo_rmf_fleet` code with unique package / node names
  (colcon refuses duplicate package names). The old `limo_rmf_fleet` was retired on 2026-12-22
  (now in `ros2_fleet/backup/old_packages/`); since then every robot has its own adapter.
* Each adapter has its own copy of the nav graph in `src/<robot>_fleet/nav_graph/0.yaml`.
* Robot watchdogs listen to their fleet's heartbeat, so `Fleet_Zenoh.sh` now has
  `ZFLEET[limo1]=limo1_fleet`, `ZFLEET[limo2]=limo2_fleet`.

Build: `cd ~/ros2_fleet && colcon build --packages-select limo1_fleet_adapter limo2_fleet_adapter`

---

## 4. The limo2 fleet adapter: capability, RobotClientAPI, payload handler

Package `limo2_fleet/limo2_fleet_adapter/limo2_fleet_adapter/`:

| File | What changed vs the shared Limo adapter |
|---|---|
| `fleet_adapter.py` | [D1] installs the delivery filter (`fleet_handle.more().consider_delivery_requests(...)`); [D2] creates the payload handler once the robots are registered |
| `payload_capability.py` | **new** — decides whether this fleet bids for a delivery |
| `payload_handler.py` | **new** — answers RMF's load/unload handshake with the jack |
| `RobotClientAPI.py` | [J1] jack client: `jack_call(robot, 'UP'|'DOWN', cb)` (non-blocking `call_async`) and `jack_state(robot)` from the latched `/<robot>/jack_state` |

### Config — `limo2_fleet/config/limo2_fleet_config.yaml`
```yaml
rmf_fleet:
  name: "limo2_fleet"
  task_capabilities: { loop: true, delivery: true }
  robots: { limo2: { charger: "limo2_dock", ... } }

payload_capability:            # read by payload_capability.py (RMF's C++ parser ignores these keys)
  mechanism: "screw_jack"
  accepted_skus: ["pallet"]    # the ONLY item type limo2 bids for
  accepted_handlers: []        # [] = requests need not name a handler
  require_jack_down: true      # bid only while /limo2/jack_state == '0'
  max_items: 1
  max_load_kg: 2.0             # TODO: real jack + Limo payload rating

sku_catalogue:                 # kg per unit - RMF payloads carry no weight
  pallet: 0.5                  # TODO: real pallet weight

payload_handler:
  handlers: []                 # [] = serve every load/unload addressed to THIS fleet
  jack_robots: ["limo2"]
  timeout_s: 20                # FAILED if the jack has not answered by then
  cancel_on_load_failure: true # see §5
```

### `payload_capability.py` — who bids
RMF calls it for the pickup and the dropoff of every delivery **before the fleet bids**. It returns a
`Confirmation`: accept → bid; errors → no bid (reasons appear in the dispatcher's result and the dashboard):
* item type (`sku`) must be in `accepted_skus` → **only pallets reach limo2**;
* total items ≤ `max_items`, weight (from `sku_catalogue`) ≤ `max_load_kg`;
* pickup only: the jack must be **DOWN (`0`)** and its server online — a load must start from the bottom.

Example (`small_box` request):
```
Not bidding: [limo2_fleet] pickup: sku 'small_box' not handled by screw_jack (accepted: ['pallet'])
→ dispatcher: "No fleet adapters offered a bid for task [delivery.dispatch-0]"
```

### `payload_handler.py` — the load/unload handshake
RMF's delivery task (`rmf_fleet_adapter` `tasks/Delivery.cpp`) is: *GoToPlace(pickup) → DispenseItem →
GoToPlace(dropoff) → IngestItem*. The two item steps are a **topic handshake** RMF runs itself:

| Step | RMF publishes (every 1 s, whole phase) | Handler does | Handler answers |
|---|---|---|---|
| Load at pick-up | `/dispenser_requests` (`rmf_dispenser_msgs`) | `jack_call(robot, 'UP')` | `/dispenser_results`: `ACKNOWLEDGED` → `SUCCESS` / `FAILED` |
| Unload at drop-off | `/ingestor_requests` (`rmf_ingestor_msgs`) | `jack_call(robot, 'DOWN')` | `/ingestor_results`: same |

Details that matter (all learned from the RMF source and live runs):
* **Which requests are ours**: `transporter_type` = the fleet name RMF assigned → only `limo2_fleet` requests.
  `request_guid` = the **task id** → the robot is found with `update_handle.more().current_task_id()`.
  No handler name is needed (the dashboard sends none).
* **One jack move per request**: RMF re-publishes the request every second for the whole phase, so jobs are keyed
  by (kind, request_guid); repeats only re-send the latest answer. Pickup and dropoff share the task id → the
  key includes the kind.
* **Always answer**: RMF has **no timeout** — FAILED on no robot, server unreachable, refusal, or `timeout_s`.
* **Never publish dispenser/ingestor *state* messages**: once acknowledged, RMF treats a newer state that does not
  list the request as *completed* — that could turn a failed jack move into a success.
* **A failed LOAD does not stop an RMF delivery** (seen live: the robot drove on to the drop-off). The handler
  therefore sends a `cancel_task_request` itself when a load fails (`cancel_on_load_failure`).
* Non-blocking only: `RobotAPI` spins one thread; a blocking 3.5 s call would freeze pose updates and Nav2
  callbacks for the whole fleet.

---

## 5. How a delivery runs through RMF, step by step

The request the dashboard sends (no handler, quantity always 1):
```json
{"type": "dispatch_task_request",
 "request": {"category": "delivery",
   "description": {"pickup":  {"place": "1", "payload": [{"sku": "pallet", "quantity": 1}]},
                   "dropoff": {"place": "2", "payload": [{"sku": "pallet", "quantity": 1}]}},
   "requester": "wms"}}
```

Live timeline (task `delivery.dispatch-3`, sent from the dashboard):
```
 0.0 s  request on /task_api_requests → dispatcher accepts, opens the auction
        every fleet runs its capability check: only limo2_fleet accepts "pallet" → awarded to limo2
18.0 s  limo2 drives to WP 1 (9 graph points, Nav2 leg by leg)
37.6 s  RMF: /dispenser_requests → handler ACKNOWLEDGED → /limo2/jack_up
37.9 s  jack_state MOVING_UP
41.4 s  jack_state 1  → handler SUCCESS  (3.51 s)
41.5 s  limo2 drives to WP 2
48.6 s  RMF: /ingestor_requests → ACKNOWLEDGED → /limo2/jack_down
52.1 s  jack_state 0  → SUCCESS (3.32 s) → task COMPLETED → limo2 returns to its dock
```

What happens when something goes wrong:

| Situation | Result |
|---|---|
| Item type no fleet carries (`small_box`) | nobody bids → task rejected with the reason |
| Jack not DOWN, UNKNOWN, or server offline | limo2 does not bid |
| Robot still moving when the load is asked | jack server waits ≤ 3 s, then refuses → load FAILED → task cancelled |
| ESP32 reply lost | `STATUS` cross-check decides; a running move is not aborted half way |
| Jack server dies / power loss mid-move | state `MOVING_*` → `UNKNOWN` → all moves blocked until re-zero |

---

## 6. Dashboard: the Delivery panel

Repo `dashboard/` (React + Vite UI, `server/control-server.mjs`, `server/fleet_bridge.py` rclpy bridge).

**New task → Patrol | Delivery.** Patrol keeps Single / Multiple / Demo unchanged. Delivery:
1. pick the **pick-up node (P)** then the **drop-off node (D)** — from the list or on the map; a third click
   replaces the drop-off; *Swap* flips them;
2. choose the **Payload** (dropdown, currently only **Pallet** — "Carried by: limo2 (screw jack)");
3. **Review & send delivery** → the review shows the request and that only fleets able to carry the item bid.

No quantity and no handler: the operator says **what** to move; RMF and the fleets' capability checks decide
**who** moves it.

| File | Change |
|---|---|
| `src/core/models.ts` | `TaskType = 'patrol' | 'delivery'`, `TaskSpec.payload` |
| `src/state/uiStore.ts` | compose mode `delivery`: draft = [pick-up, drop-off] |
| `src/components/tasks/Composer.tsx` | Patrol/Delivery tabs, P/D selection, payload dropdown (`ITEM_TYPES`) |
| `src/components/map/GlobalMap.tsx` | map select bar: "pick-up X → drop-off Y" |
| `src/components/tasks/TasksPanel.tsx` | "Delivering" progress label |
| `src/adapters/live/LiveFleetAdapter.ts` | sends `{kind:'delivery', places:[pickup, dropoff], payload}`; task type from the RMF category |
| `src/adapters/mock/MockFleetAdapter.ts` | fleet list: `limo1_fleet` (Limo 1), `limo2_fleet` (Limo 2 · jack) |
| `server/control-server.mjs` | validates deliveries (2 different nodes, item type); FMS adapters **limo1** and **limo2** replace the old combined limo adapter (Fleet control → Start RMF) |
| `server/fleet_bridge.py` | `make_delivery()` builds the RMF request; delivery places parsed from requests, responses and bid notices |

### 2026-12-01: delivery phases, Home, all comm modes
* **Phases on the task and robot cards** — `fleet_bridge.py delivery_stage()` reads the RMF task state
  (`Dispense items` / `Ingest items` event status): *Going to pick-up P → Loading at P · jack UP → Carrying to D ·
  jack UP → Unloading at D · jack DOWN → Delivered at D* (or *Load / Unload failed*). Each change is also a timeline
  event. Label text: `src/core/delivery.ts`.
* **Jack firmware v5.2** (limit switches): moves end on the switch; the panel has **Home jack** (`/limo2/jack_home`,
  down to the bottom switch, saves 0) next to Re-zero.
* **Comm modes:** Zenoh — everything. Zenoh select — limo2's allow-list (`Fleet_Zenoh.sh ZSELKEYS`) has
  jack_up/down/state + jack_home/jog/mark_down/mark_up. VDA 5050 — deliveries and Raise / Lower work (actions
  pick / drop via the bridge); Home / Re-zero are disabled there (not VDA actions).

Run: `cd dashboard && npm run control` (port 8787) and `npm run dev` (http://localhost:5173).
Known limitation: tasks finished while the control server was down/restarting can stay shown as "Dispatched"
(RMF does not re-publish old task states).

---

## 7. Launch, operate, recover

```bash
# robots (limo2 starts its jack server as "+ payload server")
cd ~/Desktop && ./Fleet_Zenoh.sh start --robots limo2        # limo2 parked on its dock
# RMF - or from the dashboard: Fleet control → Start RMF
zenoh0; ros2 run rmf_traffic_ros2 rmf_traffic_schedule
zenoh0; ros2 run rmf_task_ros2 rmf_task_dispatcher
zenoh0; ros2 run limo1_fleet_adapter fleet_adapter -c ~/ros2_fleet/src/limo1_fleet/config/limo1_fleet_config.yaml -n ~/ros2_fleet/src/limo_rmf_fleet/nav_graph/0.yaml
zenoh0; ros2 run limo2_fleet_adapter fleet_adapter -c ~/ros2_fleet/src/limo2_fleet/config/limo2_fleet_config.yaml -n ~/ros2_fleet/src/limo_rmf_fleet/nav_graph/0.yaml
```

Checks:
```bash
zenoh0; ros2 topic echo /limo2/jack_state --qos-durability transient_local --qos-reliability reliable
ros2 service call /limo2/jack_up std_srvs/srv/Trigger          # manual test (state must be 0)
ssh agilex@192.168.0.141 '~/esp32_jack/jack_ctl.py status; ~/esp32_jack/jack_ctl.py history 10'
```

Recover a jack stuck in the middle (state `UNKNOWN`):
```bash
ssh agilex@192.168.0.141 'kill -INT $(pgrep -f "[j]ack_server.py")'   # the server owns the ESP32
ssh -t agilex@192.168.0.141 '~/esp32_jack/jack_rezero.py'              # hold ↓ until fully down, Ctrl+C, Enter
ssh agilex@192.168.0.141 '~/esp32_jack/start_jack_server.sh'           # back to automatic
```

---

## 8. Safety rules and lessons learned

* **Never run a full 3.5 s / 3.3 s sequence from an unknown position** — the jack breaks at its end stops.
* `pyserial.readline()` with a short timeout returns **partial lines** → replies were lost and a move was aborted
  half way (that is how the jack ended up in the middle once). Fixed with an own line buffer + `STATUS` cross-check.
* Opening the serial port **reboots the ESP32** — a "reconnect" is a reset; keep the port open.
* RMF delivery facts: no timeout on the load/unload handshake; a failed load does **not** abort the task; dispenser
  *state* messages can mark a step completed; the request is re-sent every second.
* `pkill -f <pattern>` / `pgrep -f` from a shell whose own command line contains the pattern kills that shell — use
  bracket patterns or a script file.
* Robot-moving check must allow the robot to finish braking (3 s settle).
* The lidar shares the USB hub: plug the ESP32 in before starting the stack.

---

## 9. Adding another delivery robot / item type

1. Mechanism server on the robot (like `jack_server.py`): services for load/unload + a latched state topic.
2. Its own fleet (`<robot>_fleet`) with `task_capabilities.delivery: true`, a `payload_capability` block listing
   **its** item types (e.g. `accepted_skus: ["small_box"]`) and a `payload_handler` block; reuse
   `payload_capability.py` / `payload_handler.py` (map load/unload to that robot's services).
3. `Fleet_Zenoh.sh`: `ZFLEET[<robot>]=<robot>_fleet`, `ZPAYLOAD[<robot>]=<server path>`.
4. Dashboard: add the item type to `ITEM_TYPES` in `Composer.tsx`, the adapter to `FMS` in `control-server.mjs`
   and the fleet to `FLEETS` in `MockFleetAdapter.ts`.

RMF then sends each item type only to the fleets that can carry it; with two robots in one fleet the handler
finds the right one by task id.

---

## 10. File map and open items

| Where | What |
|---|---|
| `ros2_fleet/src/limo2_fleet/` | limo2 adapter package, config, `esp32_jack/` (firmware, jack server, tools) |
| `ros2_fleet/src/limo1_fleet/` | limo1 adapter package + config (patrol only) |
| `ros2_fleet/backup/old_packages/limo_rmf_fleet/` | old combined Limo adapter, retired 2026-12-22 |
| `ros2_fleet/src/{hiwonder1,hiwonder2,turtlebot1}_fleet/config/` | `delivery: false` |
| `ros2_fleet/scripts/zenoh/Fleet_Zenoh.sh`, `fleet_zenoh/robot_zenoh.sh` | `ZFLEET` split, `ZPAYLOAD`, `+ payload server` step |
| `dashboard/` | Delivery panel, limo1/limo2 adapters in Fleet control |
| limo2 `/etc/udev/rules.d/ydlidar.rules` | `/dev/ydlidar` locked to USB socket 1-2.4 |

Open items:
* `max_load_kg` and the pallet weight are placeholders.
* **Limit switches** — timing drifts with battery voltage and load; switches would let the ESP32 stop at the true ends.
* Alignment under the pallet: Nav2 stops within ~0.15 m — a fine-docking step may be needed for real pallets.
* Dock heading: robots return facing ~0° instead of 180°.
* "Cancel on failed load" is implemented but not yet exercised live.
