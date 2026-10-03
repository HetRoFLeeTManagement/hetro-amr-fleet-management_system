# hetro-amr-fleet-management_system
here have demostrated fms capability of multiamr coordniating system like open rmf 

## Dashboard

Web dashboard for the Limo, Hiwonder and TurtleBot Open-RMF fleets on the CAAR Lab hall map.
It currently runs on a built-in simulator, so it works without the robots.

```
npm install
npm run dev        # http://localhost:5173
```

- `public/site/` — the map (`caarlab_hall_edited`) and the shared RMF nav graph (`0.yaml`)
- `src/adapters/FleetAdapter.ts` — the interface a live RMF / ROS 2 backend implements
- `src/adapters/mock/` — the simulator used until then
- **Developer** button (top bar) — manual Nav2 goal and pose estimate per robot
