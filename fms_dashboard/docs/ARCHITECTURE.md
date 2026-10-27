# Architecture

## Layers

```
┌──────────────────────────── Components (React) ────────────────────────────┐
│ Header · FleetPanel · GlobalMap · TasksPanel · DevPanel                     │
└───────────▲───────────────────────────────────────────────┬────────────────┘
            │ read (selectors)                              │ commands
┌───────────┴──────────── State (zustand) ───────────┐      │
│ fleetStore: map, amrs, tasks, fleet   (adapter-owned)│      │
│ uiStore: selection, task draft, developer tool      │      │
│ motion: pose samples for 60 fps interpolation       │      │
└───────────▲─────────────────────────────────────────┘      │
            │ FleetSink: setMap · upsertAmrs · upsertTask · setFleet · event
┌───────────┴──────────────── FleetAdapter ────────────────────▼──────────────┐
│ MockFleetAdapter (today)                    RmfFleetAdapter (next)            │
│ simulates the fleet in the browser          rosbridge ⇄ RMF + Nav2 topics      │
└──────────────────────────────────────────────────────────────────────────────┘
```

The adapter is the only component that knows where data comes from. The rest of the app depends on
the models in `src/core/models.ts` and the interface in `src/adapters/FleetAdapter.ts`.

## Data models

All in `src/core/models.ts`. Coordinates are metres in a y-down frame.

| Model | Key fields |
|---|---|
| `SiteMap` | `name`, `level`, `nodes`, `edges`, `occupancy` (grid), `focus` (default view bounds) |
| `MapNode` | `id` (`v<index>`), `name` (RMF name, '' if unnamed), `x`, `y`, `kind` (`patrol`/`waypoint`/`dock`), `robotId` for docks |
| `MapEdge` | `from`, `to`, `bidirectional` — one-way lanes run from → to |
| `OccupancyGrid` | `width`, `height`, `resolution`, `x0`, `y0` (top-left corner), `data` (−1 unknown, 0 free … 100 occupied) |
| `Amr` | `id`, `fleet`, `model`, `color`, `homeNodeId`, `pose`, `velocity`, `battery`, `status`, `estop {self, fleet}`, `taskId`, `path`, `topics`, `control` (`rmf`/`manual`), `navGoal` |
| `AmrPath` | `points` (with `nodeId` and patrol `stop` index), `next` (index of the next point), `purpose` (`task`/`home`/`charge`/`manual`) |
| `Task` | `id`, `label`, `nodeIds`, `status`, `participants`, `bids`, `winnerFleet`, `winnerId`, `progress {visited, total}`, `paused`, `note` |
| `Participant` / `Bid` | **per fleet**: RMF auctions tasks between fleets; a bid names the fleet's best robot |
| `FleetState` | `estop`, `demoTraffic`, `fleets`, `connection {source, status, detail}` |

Task lifecycle: `CREATED → ALLOCATING → BIDDING → AWARDED → DISPATCHED → EXECUTING → COMPLETED`,
with `QUEUED` (no robot available, retried), `CANCELLED` and `FAILED` as side exits.

## The adapter contract

`FleetAdapter` (required unless marked optional):

| Method | Purpose |
|---|---|
| `connect(sink)` / `disconnect()` | start / stop; push all data through `sink` |
| `submitTask({type:'patrol', nodeIds})` | create a task, return its id |
| `estop(id)` / `releaseEstop(id)` | single-robot stop |
| `estopAll()` / `releaseAll()` | fleet-wide stop |
| `cancelAllTasks()` / `sendAllHome()` | fleet-wide actions |
| `setDemoTraffic?(on)` | simulator only |
| `sendNavGoal?(id, pose)` / `cancelNavGoal?(id)` | developer: manual Nav2 goal |
| `setInitialPose?(id, pose)` | developer: re-localize |
| `releaseManual?(id)` | developer: hand a robot back to RMF |

`capabilities` tells the UI which optional features to show (`demoTraffic`, `devTools`).

## Rendering

* **Map** is one SVG whose `viewBox` is in map metres; pan and zoom only change the `viewBox`
  (`useCamera`), so dragging never re-renders React.
* **Occupancy grid** is rasterised once to a PNG data URL and drawn as an `<image>`.
* **Robots** are React elements for structure (colour, status, label) but their *positions* are
  written directly to the DOM in a `requestAnimationFrame` loop, interpolating between telemetry
  samples (`state/motion.ts`). Telemetry arrives at ~10 Hz; drawing runs at display rate.
* **Paused rendering fallback**: when the browser pauses frame callbacks (covered window), robots
  are redrawn on each telemetry update instead, and nothing that encodes state is animated, so the
  screen is correct the moment it becomes visible.

## The simulator (`MockFleetAdapter`)

Simulates the real fleet on the real site so the dashboard can be developed without robots.

* **Site** from `public/site/site.json` → RMF nav graph + Nav2 map (see
  [public/site/README.md](../dashboard/public/site/README.md)).
* **Robots** start on their docks with the RMF speed limits from the fleet configs (Limo and
  Hiwonder 0.25 m/s, TurtleBot 0.22 m/s, scaled by `?speed=`, default 2×). Diff-drive robots rotate
  in place before driving; hiwonder2 strafes and never turns (heading-lock).
* **Routing** is Dijkstra on the **directed** graph, so one-way lanes are respected.
* **Auction** mirrors `rmf_task_dispatcher`: allocation asks every fleet, each eligible fleet bids
  with its cheapest robot (travel time + patrol time + battery penalty), lowest bid wins. Robots
  that are E-stopped, in manual mode, busy or below 30 % battery are not eligible; robots returning
  to or charging on their dock are (finishing tasks are pre-emptible, as in RMF).
* **After a task** the robot returns to its dock and charges (RMF `finishing_request: charge`);
  it charges to 95 %. Battery drains faster while moving.
* **Demo traffic** submits a 1–3 waypoint patrol every 18–32 s while fewer than 3 tasks are active.
* **Developer overrides** behave like Nav2: goals in occupied or unknown cells are rejected, a manual
  goal pre-empts the robot's RMF task, diff-drive robots turn to the goal heading on arrival.
* **Not simulated:** RMF traffic negotiation (two robots can overlap), doors, lifts, sensor noise.
* Deterministic: the same `?seed=` and the same operator actions reproduce a run.
