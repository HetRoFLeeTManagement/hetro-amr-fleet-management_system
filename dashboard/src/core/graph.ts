import type { MapNode, Point, SiteMap } from './models';

export interface Graph {
  nodes: Map<string, MapNode>;
  adj: Map<string, { to: string; w: number }[]>;
}

export function buildGraph(map: SiteMap): Graph {
  const nodes = new Map(map.nodes.map(n => [n.id, n]));
  const adj = new Map<string, { to: string; w: number }[]>(map.nodes.map(n => [n.id, []]));
  for (const e of map.edges) {
    const a = nodes.get(e.from);
    const b = nodes.get(e.to);
    if (!a || !b) continue;
    const w = Math.hypot(a.x - b.x, a.y - b.y);
    adj.get(a.id)!.push({ to: b.id, w });
    if (e.bidirectional) adj.get(b.id)!.push({ to: a.id, w });
  }
  return { nodes, adj };
}

export function shortestPath(graph: Graph, from: string, to: string): string[] | null {
  if (!graph.nodes.has(from) || !graph.nodes.has(to)) return null;
  if (from === to) return [from];
  const dist = new Map<string, number>([[from, 0]]);
  const prev = new Map<string, string>();
  const open = new Set([from]);
  const done = new Set<string>();
  while (open.size) {
    let u = '';
    let best = Infinity;
    for (const id of open) {
      const d = dist.get(id)!;
      if (d < best) { best = d; u = id; }
    }
    open.delete(u);
    done.add(u);
    if (u === to) break;
    for (const { to: v, w } of graph.adj.get(u)!) {
      if (done.has(v)) continue;
      const nd = best + w;
      if (nd < (dist.get(v) ?? Infinity)) {
        dist.set(v, nd);
        prev.set(v, u);
        open.add(v);
      }
    }
  }
  if (!dist.has(to)) return null;
  const path = [to];
  while (path[0] !== from) path.unshift(prev.get(path[0])!);
  return path;
}

export function routeThrough(graph: Graph, ids: string[]): string[] | null {
  if (!ids.length) return null;
  const out = [ids[0]];
  for (let i = 1; i < ids.length; i++) {
    const seg = shortestPath(graph, ids[i - 1], ids[i]);
    if (!seg) return null;
    out.push(...seg.slice(1));
  }
  return out;
}

export function polylineLength(pts: Point[]): number {
  let total = 0;
  for (let i = 1; i < pts.length; i++) total += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
  return total;
}

export function routePoints(graph: Graph, ids: string[]): Point[] | null {
  // Ids the map does not know (e.g. tasks rebuilt after a dashboard restart without their places) are skipped -
  // an unknown id used to crash the whole page (undefined point).
  const known = ids.filter(id => graph.nodes.has(id));
  const route = routeThrough(graph, known);
  if (!route) return null;
  const pts = route.map(id => graph.nodes.get(id)).filter((p): p is NonNullable<typeof p> => !!p);
  return pts.length ? pts : null;
}
