# Building nav_graph/0.yaml for the Limo warehouse

1. Map with the TG30 (already done: `warehouse_tg30.yaml` at 0.025 m grid).
2. Author the graph in **rmf-site-editor** on that map image
   (pixel-per-meter from the map yaml `resolution`).
3. Export `.site.json` -> `run.py` -> `building.yaml` ->
   `building_map_generator nav` -> `0.yaml`.
4. **Y-axis check** (site editors have bitten us before): a waypoint you
   placed in the map's north must have LARGER y in 0.yaml. If inverted,
   negate every vertex y (`v' = (x, -y)`).
5. MUST-HAVE semantics:
   * `limo_1_charger`, `limo_2_charger` — `is_charger`, `is_parking_spot`,
     `is_holding_point` all true, placed at the physical charging spots.
   * `is_holding_point: true` on every junction / corridor node where a
     robot may legally wait (negotiation needs them for yields).
   * Aisles narrower than 1.2 m: keep lanes UNIDIRECTIONAL
     (vicinity 0.6 m x2 robots = 1.2 m negotiation trigger).
6. Validate before first run:
       python3 ../scripts/validate_graph.py 0.yaml
   Zero dead-ends + every named waypoint reachable from both chargers.
