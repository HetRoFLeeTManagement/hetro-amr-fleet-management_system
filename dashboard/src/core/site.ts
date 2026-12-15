import type { Bounds, MapEdge, MapNode, OccupancyGrid, SiteMap } from './models';
import { rotate, unrotate } from './view';

// Converters from RMF / Nav2 artefacts to the dashboard's SiteMap. Shared by every adapter:
// the mock loads the files from /public/site, a live adapter would feed the same functions from
// /map (OccupancyGrid) and /nav_graphs.

interface RmfVertexParams { name?: string; is_charger?: boolean; is_parking_spot?: boolean; is_holding_point?: boolean }
type RmfVertex = [number, number, RmfVertexParams?];
type RmfLane = [number, number, Record<string, unknown>?];
export interface RmfNavGraph { building_name?: string; levels: Record<string, { vertices: RmfVertex[]; lanes: RmfLane[] }> }

/** Parses an RMF `nav_graph/0.yaml`. `chargers` maps robot id → its `charger` waypoint from the fleet config. */
export function navGraphFromRmf(graph: RmfNavGraph, chargers: Record<string, string>): { level: string; nodes: MapNode[]; edges: MapEdge[] } {
  const [level, data] = Object.entries(graph.levels)[0];
  const nodes: MapNode[] = data.vertices.map(([rx, ry, p = {}], i) => {
    const { x, y } = rotate(rx, -ry); // ROS map frame -> dashboard frame (y down + view rotation)
    const raw = (p.name ?? '').trim();
    const name = raw === '<Unnamed>' ? '' : raw;
    const isDock = !!(p.is_charger || p.is_parking_spot);
    const robotId = Object.keys(chargers).find(r => chargers[r] === name);
    return {
      id: `v${i}`,
      name,
      x,
      y,
      kind: isDock || robotId ? 'dock' : name ? 'patrol' : 'waypoint',
      robotId,
      holding: !!p.is_holding_point,
    };
  });

  const directed = new Set(data.lanes.map(([a, b]) => `${a}>${b}`));
  const edges: MapEdge[] = [];
  const seen = new Set<string>();
  for (const [a, b] of data.lanes) {
    const key = a < b ? `${a}-${b}` : `${b}-${a}`;
    const both = directed.has(`${b}>${a}`);
    if (both && seen.has(key)) continue;
    seen.add(key);
    edges.push({ id: `${a}>${b}`, from: `v${a}`, to: `v${b}`, bidirectional: both });
  }
  return { level, nodes, edges };
}

export interface MapYaml { resolution: number; origin: number[]; occupied_thresh?: number; free_thresh?: number; negate?: number }

/** Parses a binary (P5) PGM written by map_saver into an occupancy grid, using the yaml thresholds. */
export function occupancyFromPgm(buf: ArrayBuffer, meta: MapYaml): OccupancyGrid {
  const bytes = new Uint8Array(buf);
  let pos = 0;
  const token = () => {
    while (pos < bytes.length) {
      const c = bytes[pos];
      if (c === 35) while (pos < bytes.length && bytes[pos] !== 10) pos++;
      else if (c === 32 || c === 9 || c === 10 || c === 13) pos++;
      else break;
    }
    let s = '';
    while (pos < bytes.length && ![32, 9, 10, 13].includes(bytes[pos])) s += String.fromCharCode(bytes[pos++]);
    return s;
  };
  if (token() !== 'P5') throw new Error('Only binary PGM (P5) maps are supported');
  const width = Number(token());
  const height = Number(token());
  const maxVal = Number(token());
  pos++;
  const occ = meta.occupied_thresh ?? 0.65;
  const free = meta.free_thresh ?? 0.25;
  const data = new Int8Array(width * height);
  for (let i = 0; i < width * height; i++) {
    const v = bytes[pos + i];
    const p = meta.negate ? v / maxVal : (maxVal - v) / maxVal;
    data[i] = p > occ ? 100 : p < free ? 0 : -1;
  }
  const [ox, oy] = meta.origin;
  return { width, height, resolution: meta.resolution, x0: ox, y0: -(oy + height * meta.resolution), data };
}

/** Occupancy at a point (dashboard frame): -1 unknown / off-map, 0 free … 100 occupied. The grid itself is kept
 *  unrotated (y-down frame); the view rotation is undone here and applied to its image in MapLayers. */
export function occupancyAt(grid: OccupancyGrid, dx: number, dy: number): number {
  const { x, y } = unrotate(dx, dy);
  const col = Math.floor((x - grid.x0) / grid.resolution);
  const row = Math.floor((y - grid.y0) / grid.resolution);
  if (col < 0 || row < 0 || col >= grid.width || row >= grid.height) return -1;
  return grid.data[row * grid.width + col];
}

export function boundsOf(points: { x: number; y: number }[], pad = 0): Bounds {
  const xs = points.map(p => p.x);
  const ys = points.map(p => p.y);
  return { minX: Math.min(...xs) - pad, minY: Math.min(...ys) - pad, maxX: Math.max(...xs) + pad, maxY: Math.max(...ys) + pad };
}

export function buildSite(name: string, graph: RmfNavGraph, chargers: Record<string, string>, occupancy: OccupancyGrid | null, clip?: Bounds): SiteMap {
  const { level, nodes, edges } = navGraphFromRmf(graph, chargers);
  // with a crop, frame the whole building (it is what is drawn); otherwise the nav-graph area
  return { name, level, nodes, edges, occupancy, clip, focus: clip ?? boundsOf(nodes, 1.6) };
}
