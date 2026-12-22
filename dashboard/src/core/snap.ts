// 2026-12-14: "Graph view" of the map - draw each robot on the RMF nav graph (on its lane / node) instead of at its
// raw TF pose. Display only: commands, tasks and telemetry still use the real pose. Small localization / tracking
// offsets (a few cm to ~0.2 m) no longer make robots look off their lanes.
import type { AmrPath, MapEdge, MapNode, SiteMap } from './models';

export interface DrawPose { x: number; y: number; yaw: number }
interface Seg { ax: number; ay: number; bx: number; by: number; len2: number; yaw: number }

const SNAP_LANE_M = 0.8; // farther than this from every lane: show the real pose (robot is genuinely off the graph)
const SNAP_NODE_M = 0.25; // this close to a node: sit exactly on the node

// 2026-12-22: which lane a robot is on is remembered per robot. Taking the nearest lane anew in every frame made a robot
// a few cm off its lane jump onto the crossing lane at an intersection (turned by 90 deg) and back.
const TURN_COST_M = 0.6; // a lane at right angles to the robot's heading counts as this much farther away
const ROUTE_BONUS_M = 0.3; // a lane on the robot's current RMF route counts as this much nearer
const KEEP_M = 0.12; // a lane off the current straight line must be better by this much before the robot changes to it
const onLane = new Map<string, Seg>();
const routeCache = new Map<string, { path: AmrPath; next: number; lanes: Set<Seg> }>();

let cacheFor: SiteMap | null = null;
let segs: Seg[] = [];
let nodes: MapNode[] = [];

function build(map: SiteMap) {
  const byId = new Map(map.nodes.map(n => [n.id, n] as const));
  segs = map.edges
    .map((e: MapEdge) => {
      const a = byId.get(e.from);
      const b = byId.get(e.to);
      if (!a || !b) return null;
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      return { ax: a.x, ay: a.y, bx: b.x, by: b.y, len2: dx * dx + dy * dy, yaw: Math.atan2(dy, dx) };
    })
    .filter((s): s is Seg => !!s && s.len2 > 1e-6);
  nodes = map.nodes;
  cacheFor = map;
  onLane.clear();
  routeCache.clear();
}

const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

/** Same lane, or the next / previous one in a straight line (the robot just drives on: no hold-back at the node). */
function sameLine(s: Seg, c: Seg): boolean {
  if (s === c) return true;
  if (Math.abs(Math.sin(s.yaw - c.yaw)) > 0.1) return false;
  return Math.abs((s.ax - c.ax) * Math.sin(c.yaw) - (s.ay - c.ay) * Math.cos(c.yaw)) < 0.1;
}

/** Lanes of the route piece the robot is on now (one piece back, two ahead). */
function routeLanes(id: string, path: AmrPath | null | undefined): Set<Seg> | null {
  if (!path) return null;
  const c = routeCache.get(id);
  if (c && c.path === path && c.next === path.next) return c.lanes;
  const lanes = new Set<Seg>();
  const pts = path.points;
  for (let i = Math.max(1, path.next - 1); i <= Math.min(pts.length - 1, path.next + 1); i++) {
    const a = pts[i - 1];
    const b = pts[i];
    const len = Math.hypot(b.x - a.x, b.y - a.y);
    if (len < 1e-3) continue;
    const on = (x: number, y: number) => {
      const along = ((x - a.x) * (b.x - a.x) + (y - a.y) * (b.y - a.y)) / len;
      const side = Math.abs((x - a.x) * (b.y - a.y) - (y - a.y) * (b.x - a.x)) / len;
      return side < 0.1 && along > -0.1 && along < len + 0.1;
    };
    for (const s of segs) if (on(s.ax, s.ay) && on(s.bx, s.by)) lanes.add(s);
  }
  routeCache.set(id, { path, next: path.next, lanes });
  return lanes;
}

/** Pose drawn in Graph view: nearest point on the robot's lane (or the node, when close), heading along the lane. */
export function snapToGraph(id: string, p: DrawPose, map: SiteMap | null, path?: AmrPath | null): DrawPose {
  if (!map) return p;
  if (cacheFor !== map) build(map);
  const route = routeLanes(id, path);
  const current = onLane.get(id);
  let best: { cost: number; seg: Seg; x: number; y: number; yaw: number } | null = null;
  for (const s of segs) {
    const k = Math.max(0, Math.min(1, ((p.x - s.ax) * (s.bx - s.ax) + (p.y - s.ay) * (s.by - s.ay)) / s.len2));
    const x = s.ax + k * (s.bx - s.ax);
    const y = s.ay + k * (s.by - s.ay);
    const d = Math.hypot(p.x - x, p.y - y);
    if (d > SNAP_LANE_M) continue;
    const cost =
      d + TURN_COST_M * Math.abs(Math.sin(p.yaw - s.yaw)) - (route?.has(s) ? ROUTE_BONUS_M : 0) - (current && sameLine(s, current) ? KEEP_M : 0);
    if (!best || cost < best.cost) best = { cost, seg: s, x, y, yaw: s.yaw };
  }
  if (!best) {
    onLane.delete(id);
    return p;
  }
  onLane.set(id, best.seg);
  let { x, y } = best;
  // pull smoothly onto the nearest node inside SNAP_NODE_M (no hard snap: that made 25 cm jumps on screen)
  let near: MapNode | null = null;
  let nodeD = Infinity;
  for (const n of nodes) {
    const d = Math.hypot(n.x - x, n.y - y);
    if (d < nodeD) {
      nodeD = d;
      near = n;
    }
  }
  if (near && nodeD < SNAP_NODE_M) {
    const k = (1 - nodeD / SNAP_NODE_M) ** 2; // 0 at the edge of the radius, 1 on the node
    x += (near.x - x) * k;
    y += (near.y - y) * k;
  }
  // heading: the lane direction (either way) closest to where the robot really points
  const fwd = best.yaw;
  const yaw = Math.abs(wrap(p.yaw - fwd)) <= Math.PI / 2 ? fwd : wrap(fwd + Math.PI);
  return { x, y, yaw };
}
