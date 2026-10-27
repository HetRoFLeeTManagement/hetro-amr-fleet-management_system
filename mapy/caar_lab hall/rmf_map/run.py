import json
import yaml
import os

# ==============================================================================
# BLOCK 1: CONFIGURATION
# ==============================================================================
INPUT_FILE = "caar_lab_hall_rmf_map.site.json"
OUTPUT_FILE = "caar_hall_rmf_map_three.building.yaml"

def convert_and_flip():
    print(f"Reading {INPUT_FILE}...")
    with open(INPUT_FILE) as f:
        site = json.load(f)

    level = site["levels"]["1"]
    anchors = level.get("anchors", {})
    lanes = site["navigation"]["guided"]["lanes"]
    locations = site["navigation"]["guided"]["locations"]

    # Map anchors to their location properties
    # Several locations can sit on one anchor (e.g. a stray duplicate left by the
    # editor). Keeping only the last one silently dropped limo1_dock's Charger /
    # ParkingSpot tags on 2026-10-02. Merge them: union of tags, first non-empty name.
    anchor_to_loc = {}
    for lid, loc in locations.items():
        a = str(loc["anchor"])
        if a in anchor_to_loc:
            prev = anchor_to_loc[a]
            print(f"WARNING: anchor {a} has more than one location "
                  f"('{prev.get('name', '')}' and '{loc.get('name', '')}', id {lid}) - merging tags")
            merged = dict(prev)
            merged["name"] = prev.get("name") or loc.get("name", "")
            merged["tags"] = list(dict.fromkeys(prev.get("tags", []) + loc.get("tags", [])))
            anchor_to_loc[a] = merged
        else:
            anchor_to_loc[a] = loc

# ==============================================================================
# BLOCK 2: FLOORPLAN METADATA (read first — needed for the scale fix below)
# ==============================================================================
    # site.json anchors are stored in real-world METERS.
    # building.yaml vertices must be in PIXELS of the reference drawing,
    # because building_map_generator later multiplies them by
    # floorplans[0].scale (= 1 / pixels_per_meter) to get back to meters.
    # If we write meters straight into vertices, that conversion happens
    # a second time and the whole map ends up shrunk by pixels_per_meter (e.g. 20x).
    # Fix: multiply every anchor by pixels_per_meter (ppm) here so vertices
    # are correctly in pixel-space, matching what the format expects.
    floorplan_list = []
    ppm = 20.0  # fallback only, overwritten below if a drawing is found
    if "drawings" in level:
        for did, ddata in level["drawings"].items():
            props = ddata["properties"]

            source_file = props.get("source", {}).get("Local", "default_map.png")
            filename = os.path.basename(source_file)

            trans = props.get("pose", {}).get("trans", [0.0, 0.0, 0.0])
            yaw = props.get("pose", {}).get("rot", {}).get("yaw", {}).get("deg", 0.0)
            ppm = props.get("pixels_per_meter", ppm)

            floorplan_list.append({
                "filename": filename,
                "x_offset": trans[0],
                "y_offset": trans[1],
                "yaw": yaw,
                "scale": 1.0 / ppm if ppm > 0 else 0.05
            })

    print(f"Using pixels_per_meter = {ppm} for vertex scaling")

# ==============================================================================
# BLOCK 3: VERTICES, METER->PIXEL SCALING & Y-AXIS INVERSION
# ==============================================================================
    vertices = []
    anchor_idx = {}
    flipped_count = 0

    print("Converting vertices (meters -> pixels) and flipping Y-axis...")
    for i, (aid, adata) in enumerate(anchors.items()):
        x, y = adata["Translate2D"]

        # SCALE FIX: convert from site.json meters to building.yaml pixel-space
        x_px = x * ppm
        y_px = -y * ppm  # EXACT FIX (unchanged): Y-axis inversion for pixel convention
        flipped_count += 1

        name = ""
        props = {}
        if aid in anchor_to_loc:
            loc = anchor_to_loc[aid]
            name = loc.get("name", "")
            tags = loc.get("tags", [])

            # Map tags to RMF properties
            if "Charger" in tags:
                props["is_charger"] = [4, True]
            if "ParkingSpot" in tags:
                props["is_parking_spot"] = [4, True]

            # CRITICAL SAFETY RULE: Every named location MUST be a holding point
            if name or "HoldingPoint" in tags:
                props["is_holding_point"] = [4, True]

        # Append the vertex, scaled and flipped
        vertices.append([x_px, y_px, 0.0, name, props])
        anchor_idx[aid] = i

    print(f"Scaled and flipped {flipped_count} vertices.")

# ==============================================================================
# BLOCK 4: LANES & FLOORS
# ==============================================================================
    # 4A: Convert Lanes
    lane_list = []
    for lid, ldata in lanes.items():
        a, b = ldata["anchors"]
        is_bidirectional = ldata.get("reverse") != "Disable"
        lane_list.append([
            anchor_idx[str(a)],
            anchor_idx[str(b)],
            {
                "graph_idx": [2, 0],
                "bidirectional": [4, is_bidirectional],
                "orientation": [1, ""],
                "speed_limit": [3, 0.0]
            }
        ])

    # 4B: Convert Floor Polygons
    floor_list = []
    if "floors" in level:
        for fid, fdata in level["floors"].items():
            floor_anchors = fdata["anchors"]
            # Convert anchor IDs to the new list indices
            vertex_indices = [anchor_idx[str(a)] for a in floor_anchors]
            floor_list.append({
                "parameters": {
                    "texture_name": [1, "blue_linoleum"],
                    "texture_rotation": [3, 0.0],
                    "texture_scale": [3, 1.0]
                },
                "vertices": vertex_indices
            })

# ==============================================================================
# BLOCK 4.5: FIX SCALE FOR RMF GENERATOR
# ==============================================================================
    # building_map_generator ignores floorplan scale and outputs pixels unless a measurement exists!
    v_idx = len(vertices)
    vertices.append([0.0, 0.0, 0.0, "", {}])
    vertices.append([100.0, 0.0, 0.0, "", {}])
    measurements = [[v_idx, v_idx + 1, {"distance": [3, 100.0 / ppm]}]]

# ==============================================================================
# BLOCK 5: EXPORT
# ==============================================================================
    building = {
        "name": "warehousermf",
        "levels": {
            "L1": {
                "elevation": 0.0,
                "floorplans": floorplan_list,
                "vertices": vertices,
                "lanes": lane_list,
                "walls": [],
                "measurements": measurements,
                "models": [],
                "floors": floor_list,
                "doors": []
            }
        }
    }

    with open(OUTPUT_FILE, "w") as f:
        yaml.dump(building, f, default_flow_style=None)

    print(f"Success! Wrote {OUTPUT_FILE}.")
    print("\nKey Waypoints (scaled to pixel-space, Y flipped, ready for building_map_generator):")
    for v in vertices:
        if v[3]:  # Only print waypoints that have an assigned name
            print(f"  {v[3]}: [{v[0]:.4f}, {v[1]:.4f}]")

if __name__ == '__main__':
    convert_and_flip()
