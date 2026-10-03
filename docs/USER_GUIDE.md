# User guide

How to operate the fleet dashboard. Start it with `npm run dev` in `dashboard/` and open
<http://localhost:5173>.

## The screen

```
┌──────────────────────────────── Top bar ───────────────────────────────────┐
│ Fleet Control · status · KPIs · data source · Developer · Cancel all ·     │
│ All to docks · GLOBAL E-STOP                                               │
├──────────┬─────────────────────────────────────────────┬───────────────────┤
│ Robots   │                    Map                      │ Tasks             │
│ by fleet │                                             │ (or Developer)    │
└──────────┴─────────────────────────────────────────────┴───────────────────┘
```

**Top bar**

* **Status chip** — *All systems normal*, *Attention* (low battery or a queued task),
  *N robot E-STOP*, *Fleet stopped* or *Disconnected*. Hover it for the reason.
* **KPIs** — robots ready, robots working, active tasks, tasks in auction, average battery.
* **Data source** — *Simulated data* today. *Demo tasks* toggles automatic patrol tasks in the
  simulator.
* **Developer** — switches the right panel to the developer tools (below).
* **Cancel all**, **All to docks**, **Global E-STOP** — fleet-wide actions, each asks to confirm.

**Robots panel (left)** — one card per robot, grouped by fleet:
name, status, what it is doing, battery, an **E-STOP** button, and a ▾ button for details
(model, speed, battery voltage, position, live ROS topics with their rates).
Click a card (or the robot on the map) to **highlight** it: its route is drawn boldly and
animated, other robots are dimmed. *Highlight all* / *Clear highlight* at the top.

**Map (centre)** — your site map with the RMF nav graph on top.

| Symbol | Meaning |
|---|---|
| white circle with a name | patrol waypoint (`WP 21`, `PIKACHU`…) — can be used in tasks |
| small grey dot | lane junction (unnamed) |
| grey line with ▸ | one-way lane, arrow shows the allowed direction |
| coloured square with ⚡ | a robot's dock (charger and home), in that robot's colour |
| coloured circle with a white notch | a robot; the notch points where it faces |
| dashed coloured line | a robot's planned route (dotted = going back to its dock) |
| dashed amber line | a task still being auctioned (no robot yet) |
| red octagon around a robot | that robot is E-stopped |

Scroll to zoom, drag to pan. Toolbar (top right): zoom in/out, fit, toggle labels, toggle the
routes of robots you have not highlighted. Hover anything for details.

**Tasks panel (right)** — the newest task on top. Click a card to focus it: its route is drawn
on the map and the card shows the bid details.

## Robot statuses

| Status | Meaning |
|---|---|
| Idle | available, not doing anything |
| Charging | on its dock; RMF can still give it a task if battery ≥ 30 % |
| Bidding | its fleet is bidding for a new task |
| Dispatched | won a task, route being sent |
| Executing | driving a task |
| Completed | just finished a task (goes back to its dock after a moment) |
| Returning | driving back to its dock |
| Manual | under developer control, not taking RMF tasks |
| E-Stop | stopped by an individual or the global E-STOP |

## Creating a patrol task

1. **Tasks → New task.**
2. Pick waypoints, either **From list** (search, click chips) or **On the map** (click waypoints on
   the map). The order you click is the order the robot visits them. Reorder or remove them in the
   list below.
3. **Review & create**, check the preview, **Create task**.

A one-waypoint task means "go there". The task then goes through:

| Stage | What happens |
|---|---|
| Created | submitted to RMF |
| Allocation | RMF asks each fleet whether it has an available robot |
| Bidding | each fleet bids with its best robot; lowest cost wins (shown live) |
| Winner | the winning fleet and robot are announced |
| Dispatch | the route is sent to the robot |
| Execute | the robot drives the patrol; visited stops turn green |
| Done | complete; the robot returns to its dock |

If no robot can take it, the task is **Queued** and retried automatically.

## Stopping robots

* **One robot:** its card → **E-STOP** → confirm. It halts immediately; any task it was doing is
  shown as *Paused*. Press **Release** on the card to continue.
* **Everything:** top bar → **Global E-STOP** → confirm. Every robot halts, the map gets a red
  frame and a banner, new task allocation is held. Press **Release E-STOP** (same place) to resume.
  Robots that also have their own E-STOP stay stopped until released individually.
* **Cancel all** cancels every active task; robots stop and return to their docks.
* **All to docks** cancels every active task, pauses demo tasks, and sends every robot to its own
  dock to charge.

> These buttons are operator conveniences, not a certified emergency stop. Use the robots'
> hardware stops for emergencies.

## Developer tools

The equivalent of RViz's *2D Goal Pose* and *2D Pose Estimate*, for one robot at a time.
Open with **Developer** in the top bar; **Back to tasks** returns.

1. Pick the robot.
2. Pick the tool:
   * **Nav goal** — sends the robot directly to a pose through Nav2, **bypassing RMF**. The robot
     switches to *Manual* and is withdrawn from task bidding. If it was doing a task, you are asked
     to confirm, because the task is cancelled.
   * **Pose estimate** — tells the robot where it really is (re-localization), for when AMCL is
     lost. Whatever the robot was doing is re-planned from the new pose.
3. Set the pose, either:
   * **Draw on map** — press where the robot should be, drag towards the direction it should face,
     release (Esc cancels), or
   * type **x, y** (metres) and **yaw** (degrees, counter-clockwise from +x) in the ROS map frame,
     or start from **Current pose** and adjust.
4. **Send goal** / **Set pose**. The panel shows the exact topic and message type that is
   published, and warns if the pose is inside an obstacle or in unmapped space (Nav2 would reject it).

While a robot is in *Manual*, the panel offers **Cancel Nav2 goal** and **Return to RMF**. After
*Return to RMF* the robot goes back to its dock and takes tasks again.
