import { memo, useMemo } from 'react';
import { useShallow } from 'zustand/react/shallow';
import { routePoints, type Graph } from '../../core/graph';
import { TaskStatus as T, TERMINAL_TASK, nodeLabel, type MapNode, type OccupancyGrid, type Point, type SiteMap } from '../../core/models';
import { useFleet } from '../../state/fleetStore';
import { useUi } from '../../state/uiStore';
import { viewRotationDeg } from '../../core/view';

const PRE_DISPATCH = new Set<string>([T.CREATED, T.QUEUED, T.ALLOCATING, T.BIDDING, T.AWARDED]);
export const toPoints = (pts: Point[]) => pts.map(p => `${p.x},${p.y}`).join(' ');

const FREE = [255, 255, 255];
const UNKNOWN = [238, 241, 245];
const OCCUPIED = [148, 158, 172];

function occupancyCanvas(grid: OccupancyGrid): HTMLCanvasElement {
  const canvas = document.createElement('canvas');
  canvas.width = grid.width;
  canvas.height = grid.height;
  const ctx = canvas.getContext('2d')!;
  const img = ctx.createImageData(grid.width, grid.height);
  for (let i = 0; i < grid.data.length; i++) {
    const v = grid.data[i];
    const c = v < 0 ? UNKNOWN : v >= 50 ? OCCUPIED : FREE;
    img.data.set(c, i * 4);
    img.data[i * 4 + 3] = 255;
  }
  ctx.putImageData(img, 0, 0);
  return canvas;
}

/** 2026-12-14 perf: the map image is rotated (view rotation) and cropped (site clip) ONCE here, so the browser no
 *  longer re-rotates and re-clips the whole bitmap on every animation frame (Chrome sat at ~100% CPU). */
function occupancyImage(grid: OccupancyGrid, clip?: { minX: number; minY: number; maxX: number; maxY: number }) {
  const src = occupancyCanvas(grid);
  const rot = (viewRotationDeg() * Math.PI) / 180;
  const W = grid.width * grid.resolution;
  const H = grid.height * grid.resolution;
  let r = clip;
  if (!r) {
    const c = Math.cos(rot), s = Math.sin(rot);
    const pts = [[grid.x0, grid.y0], [grid.x0 + W, grid.y0], [grid.x0, grid.y0 + H], [grid.x0 + W, grid.y0 + H]].map(([x, y]) => [c * x - s * y, s * x + c * y]);
    r = { minX: Math.min(...pts.map(p => p[0])), minY: Math.min(...pts.map(p => p[1])), maxX: Math.max(...pts.map(p => p[0])), maxY: Math.max(...pts.map(p => p[1])) };
  }
  const px = grid.resolution / 2; // output: 2 px per map cell, stays sharp when zoomed in
  const out = document.createElement('canvas');
  out.width = Math.ceil((r.maxX - r.minX) / px);
  out.height = Math.ceil((r.maxY - r.minY) / px);
  const ctx = out.getContext('2d')!;
  ctx.imageSmoothingEnabled = false;
  ctx.setTransform(1 / px, 0, 0, 1 / px, -r.minX / px, -r.minY / px);
  ctx.rotate(rot);
  ctx.drawImage(src, grid.x0, grid.y0, W, H);
  return { href: out.toDataURL('image/png'), x: r.minX, y: r.minY, w: out.width * px, h: out.height * px };
}

export const MapBase = memo(function MapBase({ map, graph }: { map: SiteMap; graph: Graph }) {
  const grid = map.occupancy;
  const clip = map.clip;
  const pic = useMemo(() => (grid ? occupancyImage(grid, clip) : null), [grid, clip]);
  return (
    <>
      {grid && pic && <image className="occupancy" href={pic.href} x={pic.x} y={pic.y} width={pic.w} height={pic.h} preserveAspectRatio="none" />}
      <g className="layer-lanes">
        {map.edges.map(e => {
          const a = graph.nodes.get(e.from)!;
          const b = graph.nodes.get(e.to)!;
          return <line key={e.id} className="lane" x1={a.x} y1={a.y} x2={b.x} y2={b.y} />;
        })}
      </g>
      <g className="layer-arrows">
        {map.edges.map(e => {
          if (e.bidirectional) return null;
          const a = graph.nodes.get(e.from)!;
          const b = graph.nodes.get(e.to)!;
          const deg = (Math.atan2(b.y - a.y, b.x - a.x) * 180) / Math.PI;
          return (
            <path
              key={e.id}
              className="lane-arrow"
              d="M-0.07 -0.065 L0.05 0 L-0.07 0.065"
              transform={`translate(${(a.x + b.x) / 2} ${(a.y + b.y) / 2}) rotate(${deg})`}
            />
          );
        })}
      </g>
    </>
  );
});

function NodeGlyph({ node, order, color }: { node: MapNode; order: number; color?: string }) {
  if (node.kind === 'dock') {
    return (
      <g style={color ? { ['--amr' as string]: color } : undefined}>
        <rect className="dock-pad" x={-0.2} y={-0.2} width={0.4} height={0.4} rx={0.08} />
        <path className="dock-bolt" d="M0.03 -0.13 L-0.07 0.02 L0 0.02 L-0.03 0.13 L0.07 -0.02 L0 -0.02 Z" />
        <text className="node-label dock-label" x={0.32} y={0}>{nodeLabel(node)}</text>
      </g>
    );
  }
  if (node.kind === 'patrol') {
    return (
      <>
        <circle className="node-hit" r={0.42} />
        <circle className="node-ring" r={0.13} />
        {order >= 0 && <text className="node-order">{order + 1}</text>}
        <text className="node-label" y={0.3}>{node.name}</text>
      </>
    );
  }
  return <circle className="node-dot" r={0.06} />;
}

export const MapNodes = memo(function MapNodes({ map }: { map: SiteMap }) {
  const draft = useUi(s => s.draft);
  const hover = useUi(s => s.hoverNode);
  const colors = useFleet(useShallow(s => Object.fromEntries(s.amrIds.map(id => [id, s.amrs[id].color]))));
  return (
    <g className="layer-nodes">
      {map.nodes.map(n => {
        const order = draft.indexOf(n.id);
        return (
          <g
            key={n.id}
            className={`node node-${n.kind}${order >= 0 ? ' picked' : ''}${hover === n.id ? ' hover' : ''}`}
            data-node={n.id}
            transform={`translate(${n.x} ${n.y})`}
          >
            <NodeGlyph node={n} order={order} color={n.robotId ? colors[n.robotId] : undefined} />
          </g>
        );
      })}
    </g>
  );
});

export const TaskRoutes = memo(function TaskRoutes({ graph }: { graph: Graph }) {
  const tasks = useFleet(useShallow(s => Object.values(s.tasks)));
  const colors = useFleet(useShallow(s => Object.fromEntries(s.amrIds.map(id => [id, s.amrs[id].color]))));
  const focused = useUi(s => s.focusedTaskId);
  const shown = tasks.filter(t => PRE_DISPATCH.has(t.status) || (t.id === focused && !TERMINAL_TASK.has(t.status)));
  return (
    <g className="layer-tasks">
      {shown.map(t => (
        <TaskRoute
          key={t.id}
          graph={graph}
          nodeIds={t.nodeIds}
          pending={PRE_DISPATCH.has(t.status)}
          focused={t.id === focused}
          color={t.winnerId ? colors[t.winnerId] : undefined}
        />
      ))}
    </g>
  );
});

const TaskRoute = memo(function TaskRoute(props: { graph: Graph; nodeIds: string[]; pending: boolean; focused: boolean; color?: string }) {
  const { graph, nodeIds, pending, focused, color } = props;
  const key = nodeIds.join(',');
  const pts = useMemo(() => routePoints(graph, key.split(',')), [graph, key]);
  if (!pts) return null;
  return (
    <g className={`task-route${pending ? ' pending' : ''}${focused ? ' focused' : ''}`} style={color ? { ['--amr' as string]: color } : undefined}>
      <polyline points={toPoints(pts)} />
      {nodeIds.map((id, i) => {
        const n = graph.nodes.get(id);
        if (!n) return null; // unknown to the map: no stop marker (never crash the page)
        return (
          <g key={`${id}-${i}`} className="task-stop" transform={`translate(${n.x} ${n.y})`}>
            <circle r={0.2} />
            <text>{i + 1}</text>
          </g>
        );
      })}
    </g>
  );
});

