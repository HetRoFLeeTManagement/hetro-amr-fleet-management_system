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
