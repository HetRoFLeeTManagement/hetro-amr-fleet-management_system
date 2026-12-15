# Map 2 (temporary, 2026-12-13)

New hall map ("momap") for the limo1-only test. Selected with the **Map 1 / Map 2** switch in the header.

| File | Source |
|---|---|
| `0.yaml` | RMF nav graph from `~/Final_momap.tar.gz` (`Final_momap/momap.yaml`): 131 vertices, 240 lanes, chargers `charger_1..5`, renumbered so `charger_1` = map origin (limo1 dock 1) |
| `momap_cleaned.yaml/.pgm` | Nav2 map from `~/momap_cleaned/` (0.05 m/px, origin −9.63, −19.5) |
| `site.json` | `chargers`: robot → charger in this graph (limo1 charger_1 = map origin, limo2 charger_2, hiwonder1 charger_3, hiwonder2 charger_4, turtlebot1 charger_5) |

Laptop side: `~/ros2_fleet/map2_tmp/` (graph + limo1 config). Robot side: limo1 `/workspace/map2_tmp/`,
started by `scripts/zenoh/Fleet_Zenoh_map2.sh`. Map 1 files are unchanged.
