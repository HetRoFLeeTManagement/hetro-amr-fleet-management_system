# HetRo AMR Fleet Management System

A fleet management system (FMS) for a heterogeneous fleet of autonomous mobile robots, coordinated
by [Open-RMF](https://www.open-rmf.org/). Robots from three vendors share one site, one map and one
navigation graph; RMF auctions tasks between the fleets and keeps the robots out of each other's way.

This repository holds the **operator dashboard**: a web app to watch the fleet on the site map,
create patrol tasks, follow the auction and execution of every task, and stop robots.

> **Status:** the dashboard is complete against a built-in simulator of the real site and fleet.
> Connecting it to the live RMF system is the next step — see
> [docs/RMF_INTEGRATION.md](docs/RMF_INTEGRATION.md).

## The fleet

| Robot | Fleet (RMF) | Platform | Dock (map x, y, yaw) |
|---|---|---|---|
| limo1 | `limo_fleet` | AgileX Limo Pro | (0.00, 2.90, 180°) |
| limo2 | `limo_fleet` | AgileX Limo Pro | (0.00, 3.75, 180°) |
| hiwonder1 | `hiwonder_fleet` | Hiwonder MentorPi | (0.00, 4.60, 180°) |
| hiwonder2 | `hiwonder_fleet` | Hiwonder MentorPi, mecanum (heading-lock) | (0.00, 5.40, −90°) |
| turtlebot1 | `turtlebot_fleet` | TurtleBot3 Burger | (0.00, 6.25, 180°) |

All five run ROS 2 Humble with Nav2 on the shared map `caarlab_hall_edited`, over Zenoh, with one
RMF fleet adapter per fleet on the hub laptop. Site: CAAR Lab hall, level `L1`, a 76-waypoint nav
graph with mostly one-way lanes.

## Repository layout

```
.
├── dashboard/                  Operator web app (React + TypeScript + Vite)
│   ├── README.md               Developer guide: run, structure, conventions
│   ├── public/site/            The site: map image + yaml, RMF nav graph, site.json
│   ├── scripts/update-site.sh  Refresh the site data after the map or graph changes
│   └── src/                    Application source
└── docs/
    ├── USER_GUIDE.md           How to operate the dashboard
    ├── ARCHITECTURE.md         How the dashboard is built, data models, simulator
    └── RMF_INTEGRATION.md      How to connect it to the live RMF / ROS 2 system
```

## Quick start

Requires Node.js 20.19 or newer (`dashboard/.nvmrc` pins 24).

```bash
cd dashboard
npm install
npm run dev
```

Open <http://localhost:5173>. The simulator starts automatically: five robots on their docks, demo
patrol tasks arriving every 20–30 s.

## Documentation

| If you want to… | Read |
|---|---|
| use the dashboard (tasks, E-STOP, developer tools) | [docs/USER_GUIDE.md](docs/USER_GUIDE.md) |
| change or extend the code | [dashboard/README.md](dashboard/README.md) |
| understand the design and the data models | [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) |
| hook it up to the real robots | [docs/RMF_INTEGRATION.md](docs/RMF_INTEGRATION.md) |
| update the map or the nav graph | [dashboard/public/site/README.md](dashboard/public/site/README.md) |

## Safety

The dashboard's E-STOP buttons are operator conveniences, **not** a certified safety function. Each
robot's own hardware stop and the robot-side RMF watchdog (which halts a robot within 3 s of losing
its fleet adapter) remain the primary safety layers.

## License

[Apache License 2.0](LICENSE)
