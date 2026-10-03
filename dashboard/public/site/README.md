# Site data

What the simulator loads, and what a live adapter should cross-check against ROS.

| File | What | Source |
|---|---|---|
| `site.json` | Manifest: site name, nav graph file, map yaml | written by `scripts/update-site.sh` |
| `0.yaml` | RMF nav graph, building `warehousermf`, level `L1`: 76 vertices, 131 directed lanes, 5 docks | `nav_graph/0.yaml` from the fleet packages (identical in limo, hiwonder and turtlebot), regenerated 2026-10-02 |
| `caarlab_hall_edited.yaml` | Nav2 map metadata: 0.05 m/px, origin (−13.2, −23.2), trinary | `~/caarlab_maps/` |
| `caarlab_hall_edited.pgm` | Map image, 571 × 609 px | `~/caarlab_maps/` (md5 `1eba0d3fb656c6cd9f63381cc807cc89`) |

Coordinates in both files are in the ROS `map` frame (y up). The dashboard flips them on load.

## Updating

When the map or the nav graph changes:

```bash
cd dashboard
npm run update-site -- <path/to/0.yaml> <path/to/map.yaml> ["Site name"]
```

The script checks the graph parses, lists its docks, copies the yaml and its image, rewrites
`site.json` and prints checksums. Then reload the dashboard.

Docks are tied to robots through the `charger` names in the fleet configs (`limo1_dock` …
`turtlebot_dock`), mirrored in `ROBOTS` in `src/adapters/mock/MockFleetAdapter.ts`. If a dock is
renamed, update it there too; a robot whose charger is missing from the graph is skipped with an
error message.

> Two versions of `caarlab_hall_edited.pgm` exist on the laptop: `~/mapy` / `~/caar_lab hall`
> (md5 `181acd2a…`, the one recorded on the robots on 2026-09-14) and the newer `~/caarlab_maps`
> (`1eba0d3f…`, 2026-10-02) used here. Confirm which one the robots run.
