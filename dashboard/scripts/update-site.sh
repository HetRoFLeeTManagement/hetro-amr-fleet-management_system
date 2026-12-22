#!/usr/bin/env bash
# WHAT    : puts a new map and navigation graph into the dashboard page
# USED BY : by hand, after changing the map (all modes)
# RUNS ON : laptop
# USAGE   : scripts/update-site.sh <nav_graph/0.yaml> <map.yaml> ["Site name"]
#
# Replace the dashboard's site data with a new RMF nav graph and Nav2 map.
#
#   scripts/update-site.sh <nav_graph/0.yaml> <map.yaml> ["Site name"]
#
# Example (from the RMF workspace on the hub laptop):
#   scripts/update-site.sh ~/ros2_fleet/src/limo1_fleet/nav_graph/0.yaml ~/caarlab_maps/caarlab_hall_edited.yaml
set -euo pipefail

if [[ $# -lt 2 ]]; then
  sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'
  exit 1
fi

graph=$1
map=$2
dest="$(cd "$(dirname "$0")/.." && pwd)/public/site"
name=${3:-$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["name"])' "$dest/site.json" 2>/dev/null || echo "Site")}

[[ -f $graph ]] || { echo "nav graph not found: $graph" >&2; exit 1; }
[[ -f $map ]] || { echo "map yaml not found: $map" >&2; exit 1; }
image=$(sed -n 's/^image:[[:space:]]*//p' "$map" | tr -d "\"'" | tr -d '[:space:]')
image_path="$(dirname "$map")/$image"
[[ -f $image_path ]] || { echo "map image not found: $image_path (from 'image:' in $map)" >&2; exit 1; }

python3 - "$graph" <<'PY'
import sys, yaml
g = yaml.safe_load(open(sys.argv[1]))
level, data = next(iter(g["levels"].items()))
v, l = data["vertices"], data["lanes"]
names = [x[2].get("name", "") for x in v if len(x) > 2 and x[2].get("name")]
docks = [x[2]["name"] for x in v if len(x) > 2 and (x[2].get("is_charger") or x[2].get("is_parking_spot"))]
print(f"graph OK: level {level}, {len(v)} vertices, {len(l)} lanes, {len(names)} named, docks: {', '.join(docks)}")
PY

old_map=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["map"])' "$dest/site.json" 2>/dev/null || true)
if [[ -n $old_map && $old_map != "$(basename "$map")" && -f $dest/$old_map ]]; then
  old_image=$(sed -n 's/^image:[[:space:]]*//p' "$dest/$old_map" | tr -d "\"'" | tr -d '[:space:]')
  rm -f "$dest/$old_map" "$dest/$old_image"
fi

copy() { [[ $(realpath "$1") == $(realpath -m "$2") ]] || cp "$1" "$2"; }
copy "$graph" "$dest/0.yaml"
copy "$map" "$dest/$(basename "$map")"
copy "$image_path" "$dest/$image"
python3 - "$dest/site.json" "$name" "$(basename "$map")" <<'PY'
import json, sys
json.dump({"name": sys.argv[2], "graph": "0.yaml", "map": sys.argv[3]}, open(sys.argv[1], "w"), indent=2, ensure_ascii=False)
open(sys.argv[1], "a").write("\n")
PY

echo "updated $dest:"
(cd "$dest" && md5sum 0.yaml "$(basename "$map")" "$image")
echo "Robot docks are matched by the 'charger' names in src/adapters/mock/MockFleetAdapter.ts (ROBOTS)."
