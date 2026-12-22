import { memo, useCallback, useEffect, useMemo, useRef, type RefObject } from 'react';
import { polylineLength } from '../../core/graph';
import { TONE, effectiveStatus, type Amr, type PathPoint } from '../../core/models';
import { useFleet } from '../../state/fleetStore';
import { useAmr } from '../../state/hooks';
import { interpolatedPose } from '../../state/motion';
import { useUi } from '../../state/uiStore';
import { toPoints } from './MapLayers';
import { snapToGraph } from '../../core/snap';

interface AmrEls {
  pose: SVGGElement | null;
  body: SVGGElement | null;
  done: SVGPolylineElement | null;
  todo: SVGPolylineElement | null;
}
export type AmrRegistry = Map<string, AmrEls>;

const RAD2DEG = 180 / Math.PI;
const OCTAGON = Array.from({ length: 8 }, (_, i) => {
  const a = Math.PI / 8 + (i * Math.PI) / 4;
  return `${(0.31 * Math.cos(a)).toFixed(3)},${(0.31 * Math.sin(a)).toFixed(3)}`;
}).join(' ');

function entry(reg: AmrRegistry, id: string): AmrEls {
  let e = reg.get(id);
  if (!e) {
    e = { pose: null, body: null, done: null, todo: null };
    reg.set(id, e);
  }
  return e;
}

function joinPts(pts: PathPoint[], from: number, to: number) {
  let out = '';
  for (let i = from; i < to; i++) out += `${pts[i].x},${pts[i].y} `;
  return out;
}

const pathKey = (pts: PathPoint[]) => {
  const a = pts[0];
  const b = pts[pts.length - 1];
  return `${pts.length}:${a.x.toFixed(2)},${a.y.toFixed(2)}:${b.x.toFixed(2)},${b.y.toFixed(2)}`;
};

/** Drives every robot and path polyline at display rate from the interpolated pose buffer. */
const EASE_MS = 150; // Graph view easing time constant
const eased = new Map<string, { x: number; y: number; yaw: number; t: number }>();

export function useAmrAnimation(registry: AmrRegistry, robotScale: RefObject<number>) {
  useEffect(() => {
    let raf = 0;
    let lastDraw = 0;
    const draw = (now: number) => {
      lastDraw = performance.now();
      const amrs = useFleet.getState().amrs;
      const k = robotScale.current ?? 1;
      for (const [id, el] of registry) {
        const raw = interpolatedPose(id, now);
        const a = amrs[id];
        if (!raw || !a) continue;
        // Graph view: robot drawn on its lane / node (display only), eased so a switch to another lane glides
        let p = raw;
        if (useUi.getState().mapView === 'graph') {
          const target = snapToGraph(id, raw, useFleet.getState().map, a.path);
          const prev = eased.get(id);
          if (!prev || now - prev.t > 1000) p = target;
          else {
            const k = 1 - Math.exp(-(now - prev.t) / EASE_MS);
            const dyaw = Math.atan2(Math.sin(target.yaw - prev.yaw), Math.cos(target.yaw - prev.yaw));
            p = { x: prev.x + (target.x - prev.x) * k, y: prev.y + (target.y - prev.y) * k, yaw: prev.yaw + dyaw * k };
          }
          eased.set(id, { ...p, t: now });
        } else eased.delete(id);
        el.pose?.setAttribute('transform', `translate(${p.x.toFixed(3)} ${p.y.toFixed(3)}) scale(${k.toFixed(3)})`);
        el.body?.setAttribute('transform', `rotate(${(p.yaw * RAD2DEG).toFixed(1)})`);
        const path = a.path;
        if (path && el.done && el.todo) {
          const n = Math.min(path.next, path.points.length);
          const here = `${p.x.toFixed(2)},${p.y.toFixed(2)}`;
          el.done.setAttribute('points', `${joinPts(path.points, 0, n)}${here}`);
          el.todo.setAttribute('points', `${here} ${joinPts(path.points, n, path.points.length)}`);
        }
      }
    };
    // 2026-12-14 perf: telemetry arrives at 10 Hz; drawing at the display's 60 Hz repainted the whole map SVG every
    // frame (software-rendered Chrome sat near 100% CPU and the dashboard lagged). 20 Hz is still smooth (interpolated).
    const FRAME_MS = 16; // ~60 fps (was 20 fps: steppy on a 144+ Hz screen; uncapped it drew at the screen's ~165 Hz)
    const frame = (now: number) => {
      if (now - lastDraw >= FRAME_MS) draw(now);
      raf = requestAnimationFrame(frame);
    };
    raf = requestAnimationFrame(frame);
    // Browsers pause rAF for covered windows; telemetry updates still arrive, so draw on those.
    const unsub = useFleet.subscribe((s, prev) => {
      if (s.amrs !== prev.amrs && performance.now() - lastDraw > 250) draw(performance.now() + 1000);
    });
    return () => {
      cancelAnimationFrame(raf);
      unsub();
    };
  }, [registry, robotScale]);
}

const AmrPathView = memo(function AmrPathView({ id, registry }: { id: string; registry: AmrRegistry }) {
  const amr = useAmr(id);
  const selected = useUi(s => s.selected.includes(id));
  const anySelected = useUi(s => s.selected.length > 0);
  const revealRef = useRef<SVGPolylineElement>(null);
  const path = amr?.path ?? null;
  const key = path ? pathKey(path.points) : null;

  const setDone = useCallback((el: SVGPolylineElement | null) => { entry(registry, id).done = el; }, [registry, id]);
  const setTodo = useCallback((el: SVGPolylineElement | null) => { entry(registry, id).todo = el; }, [registry, id]);

  const stops = useMemo(
    () => (path ? path.points.map((p, index) => ({ p, index })).filter(s => s.p.stop !== undefined) : []),
    // Recomputed only when the route itself changes, not on every progress update.
    [key],
  );

  useEffect(() => {
    const el = revealRef.current;
    if (!key || !path || !el) return;
    const len = polylineLength(path.points);
    el.style.strokeDasharray = `${len} ${len}`;
    const anim = el.animate(
      [
        { strokeDashoffset: len, opacity: 1 },
        { strokeDashoffset: 0, opacity: 1, offset: 0.75 },
        { strokeDashoffset: 0, opacity: 0 },
      ],
      { duration: 1300, easing: 'ease-out', fill: 'forwards' },
    );
    return () => anim.cancel();
  }, [key]);

  if (!amr || !path) return null;
  const goal = path.points[path.points.length - 1];
  return (
    <g
      className={`amr-path${selected ? ' selected' : ''}${anySelected && !selected ? ' dim' : ''}`}
      data-purpose={path.purpose}
      style={{ ['--amr' as string]: amr.color }}
    >
      <polyline className="path-done" ref={setDone} />
      <polyline className="path-todo" ref={setTodo} />
      <polyline className="path-reveal" ref={revealRef} points={toPoints(path.points)} />
      <circle className="path-goal" cx={goal.x} cy={goal.y} r={0.16} />
      <g className="path-nodes">
        {path.points.map((p, i) =>
          p.nodeId && p.stop === undefined && i > 0 ? (
            <circle key={i} className={`path-node${i < path.next ? ' visited' : i === path.next ? ' next' : ''}`} cx={p.x} cy={p.y} r={0.09} />
          ) : null,
        )}
      </g>
      <g className="path-stops">
        {stops.map(({ p, index }) => (
          <g key={index} className={`path-stop${index < path.next ? ' visited' : ''}`} transform={`translate(${p.x} ${p.y})`}>
            <rect x={-0.12} y={-0.12} width={0.24} height={0.24} transform="rotate(45)" />
            <text>{(p.stop ?? 0) + 1}</text>
          </g>
        ))}
      </g>
    </g>
  );
});

const AmrGlyph = memo(function AmrGlyph({ id, registry }: { id: string; registry: AmrRegistry }) {
  const amr = useAmr(id);
  const selected = useUi(s => s.selected.includes(id));
  const anySelected = useUi(s => s.selected.length > 0);

  const setPose = useCallback(
    (el: SVGGElement | null) => {
      entry(registry, id).pose = el;
      const a = useFleet.getState().amrs[id];
      if (el && a) el.setAttribute('transform', `translate(${a.pose.x} ${a.pose.y})`);
    },
    [registry, id],
  );
  const setBody = useCallback((el: SVGGElement | null) => { entry(registry, id).body = el; }, [registry, id]);

  if (!amr) return null;
  const status = effectiveStatus(amr);
  return (
    <g
      className={`amr${selected ? ' selected' : ''}${anySelected && !selected ? ' dim' : ''}${status === 'ESTOP' ? ' estop' : ''}${amr.status === 'CHARGING' && !amr.path ? ' docked' : ''}${liveClass(amr.live, status)}`}
      data-amr={id}
      data-tone={TONE[status]}
      style={{ ['--amr' as string]: amr.color }}
    >
      <g className="amr-pose" ref={setPose}>
        <circle className="amr-halo" r={0.42} />
        <polygon className="amr-estop-mark" points={OCTAGON} />
        <g className="amr-body" ref={setBody}>
          <circle className="amr-chassis" r={0.2} />
          <path className="amr-heading" d="M0.16 0 L0.03 -0.09 L0.03 0.09 Z" />
        </g>
        <circle className="amr-status" cx={0.15} cy={-0.15} r={0.06} />
        {amr.live && (
          <title>
            {`${amr.name} · ${amr.live.online ? `online · ${Math.abs(amr.velocity.v).toFixed(2)} m/s` : amr.status === 'STARTING' ? `starting (${amr.live.stage})` : 'offline (at dock)'}$`}
          </title>
        )}
        <g className="amr-tag" transform="translate(0 -0.36)">
          <rect className="amr-label-bg" x={-(amr.name.length * 0.052 + 0.1)} y={-0.12} width={amr.name.length * 0.104 + 0.2} height={0.24} rx={0.12} />
          <text className="amr-label">{amr.name}</text>
        </g>
      </g>
    </g>
  );
});

/** Live view: grey ghost at the dock while the stack is off, pulsing while it starts, lit up once online. */
function liveClass(live: Amr['live'], status: string) {
  if (!live) return '';
  if (live.online) return ` online${status === 'MOVING' ? ' moving' : ''}`;
  return status === 'STARTING' ? ' starting' : ' offline';
}

export function AmrPaths({ registry }: { registry: AmrRegistry }) {
  const ids = useFleet(s => s.amrIds);
  return <g className="layer-paths">{ids.map(id => <AmrPathView key={id} id={id} registry={registry} />)}</g>;
}

export function AmrRobots({ registry }: { registry: AmrRegistry }) {
  const ids = useFleet(s => s.amrIds);
  return <g className="layer-robots">{ids.map(id => <AmrGlyph key={id} id={id} registry={registry} />)}</g>;
}
