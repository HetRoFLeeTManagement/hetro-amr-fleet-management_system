# Dashboard — developer guide

React 19 + TypeScript + Vite single-page app. State in [zustand](https://github.com/pmndrs/zustand),
icons from [lucide](https://lucide.dev). No UI kit and no animation library: styling is one
stylesheet (`src/styles.css`) and all animation is CSS.

## Commands

```bash
npm install          # once
npm run dev          # dev server with hot reload → http://localhost:5173
npm run build        # type-check + production build into dist/
npm run typecheck    # type-check only
npm run preview      # serve the production build
npm run update-site -- <0.yaml> <map.yaml>   # replace the site data (see public/site/README.md)
```

The dev server listens on all interfaces, so other machines on the Fleet Wi-Fi can open
`http://<this-laptop-ip>:5173`.

## URL parameters

| Parameter | Default | Effect |
|---|---|---|
| `source` | `mock` | Which fleet adapter to use. Only `mock` exists today; add `rmf` for the live system. |
| `speed` | `2` | Simulator: robot motion speed multiplier (`1` = real RMF speeds). |
| `demo` | on | Simulator: `demo=0` starts with automatic demo tasks off. |
| `seed` | `42` | Simulator: random seed. Same seed + same clicks = same run. |

Example: `http://localhost:5173/?speed=1&demo=0`

## Source layout

```
src/
├── main.tsx                  Entry: picks the adapter, renders <App>
├── App.tsx                   Layout: header, robots panel, map, tasks/developer panel
├── styles.css                Design tokens (light theme) and all component styles
├── core/                     Pure logic, no React
│   ├── models.ts             Data models (Amr, Task, Bid, SiteMap…), status tones/labels, frame helpers
│   ├── graph.ts              Directed nav graph, Dijkstra, route helpers
│   └── site.ts               RMF nav-graph yaml + Nav2 PGM map → SiteMap
├── adapters/                 The boundary to a fleet backend
│   ├── FleetAdapter.ts       Interface every backend implements (+ FleetSink it writes to)
│   ├── index.ts              Adapter registry, selected with ?source=
│   └── mock/MockFleetAdapter.ts   In-browser simulator of the real fleet
├── state/
│   ├── fleetStore.ts         Fleet data written by the adapter (robots, tasks, map, fleet state)
│   ├── uiStore.ts            UI-only state (selection, task draft, developer tool)
│   ├── motion.ts             Pose interpolation buffer for smooth 60 fps robot motion
│   └── hooks.ts              useAdapter, useAmr, useGraph, useNodeName…
└── components/
    ├── Header.tsx            Status, KPIs, data source, Developer toggle, global actions
    ├── controls/GlobalControls.tsx   Cancel all · All to docks · Global E-STOP
    ├── fleet/FleetPanel.tsx  Robots grouped by fleet: status, battery, task, E-STOP, ROS topics
    ├── tasks/TasksPanel.tsx  New-task composer + live task cards (allocation → bids → winner → progress)
    ├── dev/DevPanel.tsx      Developer overrides: manual Nav2 goal, pose estimate
    ├── map/                  The SVG map
    │   ├── GlobalMap.tsx     Container, overlays, tooltips, click/draw handling
    │   ├── MapLayers.tsx     Occupancy image, lanes, waypoints, docks, task + draft routes
    │   ├── AmrLayer.tsx      Robots and their routes (drawn per frame)
    │   ├── DevLayer.tsx      Pose arrows for developer tools and manual goals
    │   └── useCamera.ts      Pan / zoom / fit
    └── common/               Confirm dialog, toasts, status pill
```

## How data flows

```
FleetAdapter ──(FleetSink)──▶ fleetStore ──▶ components
     ▲                                            │
     └──────────── commands (useAdapter) ─────────┘
```

* An adapter is the **only** writer of fleet data. It calls `setMap`, `upsertAmrs`, `upsertTask`,
  `setFleet` and `event` on the sink; components never fabricate robot or task state.
* Components send operator commands through `useAdapter()` (`submitTask`, `estop`, `sendNavGoal`…).
* Swapping the simulator for the live system means writing one new adapter; no component changes.
  Steps are in [docs/RMF_INTEGRATION.md](../docs/RMF_INTEGRATION.md).

## Conventions that matter

* **Coordinates.** Everything inside the app is metres in a **y-down** frame (screen convention).
  The ROS map frame is y-up, so adapters convert with `toRosPose` / `fromRosPose`
  (`x, −y, −yaw`). The UI shows ROS-frame numbers to operators.
* **Waypoint names are RMF names.** `MapNode.name` is the exact RMF waypoint name; task requests
  must use it. `nodeLabel()` only formats it for display (`21` → `WP 21`).
* **Docks belong to robots** via the `charger` name in each fleet config (`turtlebot1` →
  `turtlebot_dock`), not via naming patterns.
* **State never waits for an animation.** Colours that encode status have no transitions, entrance
  animations only move content (never fade it), and robot positions also redraw on every telemetry
  update. A covered or minimised browser window pauses frame callbacks; the dashboard must still be
  correct the moment it is shown.
* **Destructive actions confirm.** E-STOP, cancel, send-to-dock and overriding a robot that is
  running an RMF task all go through `useConfirm()`; for danger dialogs, Cancel has focus.

## Testing a change

There is no test runner yet. Before pushing:

1. `npm run build` — must pass (it type-checks with `noUnusedLocals`).
2. `npm run dev` and walk the golden paths in [docs/USER_GUIDE.md](../docs/USER_GUIDE.md):
   create a task from the list and from the map, single E-STOP + release, global E-STOP + release,
   All to docks, Developer → nav goal and pose estimate.
3. Check the browser console is free of errors.

## Adapting the dashboard to your own robots (topics, frames, fleets)

Only `server/fleet_bridge.py` talks to ROS 2; the browser gets JSON from it. Edit these places:

| What | File | Where |
|---|---|---|
| Robot names, base TF frame, battery topic + voltage range | `server/fleet_bridge.py` | `ROBOTS = {…}` at the top, e.g. `'limo1': dict(base='limo1_base_link', battery=('/limo1/status', 'limo'), v=(9.9, 12.6))` (battery kinds: `limo` = limo_msgs/LimoStatus, `mv` = UInt16 millivolts, `state` = sensor_msgs/BatteryState) |
| Per-robot topics (built as `/<robot>/…`) | `server/fleet_bridge.py` | `Telemetry.__init__`: `/{name}/odom`, `/{name}/scan`, `/{name}/amcl_pose`, `/{name}/navigate_to_pose/_action/status`, `/{name}/jack_state` |
| TF (global frame) | `server/fleet_bridge.py` | `pose()`: `lookup_transform('map', <base frame>)` — change `'map'` if your global frame differs |
| Manual control topics | `server/fleet_bridge.py` | `/{robot}/initialpose`, `/{robot}/goal_pose`, `/{robot}/navigate_to_pose/_action/cancel_goal` (search `self.pub(f'/{robot}`) |
| Open-RMF topics (global) | `server/fleet_bridge.py` | `RmfFlow.__init__`: `/task_api_requests`, `/task_api_responses`, `/rmf_task/bid_notice`, `/rmf_task/bid_response`, `/dispatch_states`, `/task_state_update`, `/fleet_state_update`, `/rmf_fleet_heartbeat`, `/rmf_traffic/*` — standard RMF names, normally unchanged |
| Payload jack (optional) | `server/fleet_bridge.py` `JACK_ROBOTS`, `src/components/dev/JackControl.tsx` `JACK_ROBOTS`, `server/control-server.mjs` `POST /api/jack` (`['limo2']`) | empty / remove if you have no jack |
| Robots + fleets shown in the UI (colour, speed, dock, battery info) | `src/adapters/mock/MockFleetAdapter.ts` | `FLEETS = […]`, `ROBOTS = […]` — also used by the live view |
| Which robots each fleet adapter serves | `src/components/system/FleetDialog.tsx`, `src/components/system/SystemPanel.tsx` | `FLEET_ROBOTS = {…}` (same map in both) |
| How RMF processes are started (adapter command, config + nav graph paths) | `server/control-server.mjs` | `FMS = {…}`, `adapter(…)`; env `ROS2_FLEET`, `LAPTOP_ROUTER_IP`, `FLEET_SCRIPT` |
| Robot IPs/MACs, users, containers, workspaces, fleet per robot | `ros2_fleet/scripts/fleet_common.sh` (+ robot list `ZROBOTS` in `Fleet_Zenoh.sh`) | the control server reads both |
| Map + nav graph | `public/site/` | `0.yaml` (RMF nav graph), `*.pgm/*.yaml` (occupancy map), `site.json` |

Steps: 1) set `ROBOTS` (and topic f-strings if yours differ) in `fleet_bridge.py`; 2) the same robots/fleets in
`MockFleetAdapter.ts` and `FLEET_ROBOTS`; 3) `FMS` in `control-server.mjs` + `fleet_common.sh`; 4) your map/graph in
`public/site/`; 5) restart `npm run control` and reload the page. Keep robot and fleet names identical in all files —
they are repeated, and a mismatch fails silently.
