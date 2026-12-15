// 2026-12-14: "Graph view" of the map - draw each robot on the RMF nav graph (on its lane / node) instead of at its
// raw TF pose. Display only: commands, tasks and telemetry still use the real pose. Small localization / tracking
// offsets (a few cm to ~0.2 m) no longer make robots look off their lanes.
import type { MapEdge, MapNode, SiteMap } from './models';

export interface DrawPose { x: number; y: number; yaw: number }
interface Seg { ax: number; ay: number; bx: number; by: number; len2: number; yaw: number }

const SNAP_LANE_M = 0.8; // farther than this from every lane: show the real pose (robot is genuinely off the graph)
const SNAP_NODE_M = 0.25; // this close to a node: sit exactly on the node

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
}

const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

/** Pose drawn in Graph view: nearest point on the nearest lane (or the node, when close), heading along the lane. */
export function snapToGraph(p: DrawPose, map: SiteMap | null): DrawPose {
  if (!map) return p;
  if (cacheFor !== map) build(map);
  let best: { d: number; x: number; y: number; yaw: number } | null = null;
  for (const s of segs) {
    const k = Math.max(0, Math.min(1, ((p.x - s.ax) * (s.bx - s.ax) + (p.y - s.ay) * (s.by - s.ay)) / s.len2));
    const x = s.ax + k * (s.bx - s.ax);
    const y = s.ay + k * (s.by - s.ay);
    const d = Math.hypot(p.x - x, p.y - y);
    if (!best || d < best.d) best = { d, x, y, yaw: s.yaw };
  }
  if (!best || best.d > SNAP_LANE_M) return p;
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
