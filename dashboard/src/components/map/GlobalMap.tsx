import { LocateFixed, Maximize, Minus, OctagonX, Plus, Route, Tag, Undo2, Waypoints } from 'lucide-react';
import { useCallback, useEffect, useRef, useState, type MouseEvent as ReactMouseEvent, type PointerEvent as ReactPointerEvent, type ReactNode } from 'react';
import { effectiveStatus, nodeLabel, toRosPose } from '../../core/models';
import { useFleet } from '../../state/fleetStore';
import { useAdapter, useAmr, useGraph, useNodeName } from '../../state/hooks';
import { useUi } from '../../state/uiStore';
import { StatusPill } from '../common/StatusPill';
import { Toasts } from '../common/Toasts';
import { AmrPaths, AmrRobots, useAmrAnimation, type AmrRegistry } from './AmrLayer';
import { DevLayer } from './DevLayer';
import { MapBase, MapNodes, TaskRoutes } from './MapLayers';
import { useCamera } from './useCamera';

type Hover = { kind: 'amr' | 'node'; id: string } | null;
const NICE_LENGTHS = [1, 2, 5, 10, 20, 50];

function TipRow({ k, v }: { k: string; v: ReactNode }) {
  return (
    <div className="tip-row">
      <span>{k}</span>
      <span>{v}</span>
    </div>
  );
}

function AmrTip({ id }: { id: string }) {
  const amr = useAmr(id);
  const task = useFleet(s => (amr?.taskId ? s.tasks[amr.taskId] : undefined));
  const selected = useUi(s => s.selected.includes(id));
  if (!amr) return null;
  return (
    <>
      <div className="tip-head">
        <strong>{amr.name}</strong>
        <StatusPill status={effectiveStatus(amr)} />
      </div>
      <TipRow k="Battery" v={`${Math.round(amr.battery.soc)}%`} />
      <TipRow k="Speed" v={`${Math.abs(amr.velocity.v).toFixed(2)} m/s`} />
      <TipRow k="Task" v={task ? `${task.label} · ${task.progress.visited}/${task.progress.total}` : '—'} />
      <div className="tip-foot">{selected ? 'Click to clear highlight' : 'Click to highlight path'}</div>
    </>
  );
}

function NodeTip({ id }: { id: string }) {
  const graph = useGraph();
  const selectMode = useUi(s => s.mapSelectMode);
  const n = graph?.nodes.get(id);
  if (!n) return null;
  const kind = { patrol: 'Patrol waypoint', waypoint: 'Lane junction', dock: 'Dock · charger' }[n.kind];
  return (
    <>
      <div className="tip-head">
        <strong>{nodeLabel(n)}</strong>
      </div>
      <TipRow k="Type" v={kind} />
      <TipRow k="RMF name" v={n.name || '—'} />
      <TipRow k="Position" v={`${n.x.toFixed(2)}, ${(-n.y).toFixed(2)} m`} />
      {selectMode && n.kind === 'patrol' && <div className="tip-foot">Click to add / remove from task</div>}
    </>
  );
}

function Legend() {
  const item = (glyph: ReactNode, label: string) => (
    <span className="legend-item">
      <svg width="18" height="12" viewBox="0 0 18 12" aria-hidden="true">
        {glyph}
      </svg>
      {label}
    </span>
  );
  return (
    <div className="map-legend">
      {item(<circle cx="9" cy="6" r="3.5" className="lg-patrol" />, 'Waypoint')}
      {item(<rect x="4" y="1" width="10" height="10" rx="2" className="lg-dock" />, 'Dock')}
      {item(<path d="M2 6 H16 M11 2.5 L15 6 L11 9.5" className="lg-lane" />, 'One-way lane')}
      {item(<line x1="1" y1="6" x2="17" y2="6" className="lg-path" />, 'Robot route')}
      {item(<line x1="1" y1="6" x2="17" y2="6" className="lg-pending" />, 'Awaiting robot')}
    </div>
  );
}

function SelectBar() {
  const draft = useUi(s => s.draft);
  const mode = useUi(s => s.composeMode);
  const { removeDraftAt, clearDraft, setMapSelectMode } = useUi.getState();
  const name = useNodeName();
  return (
    <div className="select-bar anim-drop">
      <span className="select-mode-tag">
        {mode === 'delivery'
          ? 'Delivery'
          : mode === 'single'
            ? 'Single location'
            : mode === 'route'
              ? `Route · 1 task · ${draft.length} stop${draft.length === 1 ? '' : 's'}`
              : `Multiple · ${draft.length} task${draft.length === 1 ? '' : 's'}`}
      </span>
      <span className="select-seq">
        {mode === 'delivery'
          ? draft.length
            ? `pick-up ${name(draft[0])}` + (draft[1] ? ` → drop-off ${name(draft[1])}` : ' → click the drop-off node')
            : 'Click the pick-up node, then the drop-off node'
          : draft.length
            ? draft.map(name).join(mode === 'route' ? ' → ' : ', ')
            : mode === 'single'
              ? 'Click one location'
              : mode === 'route'
                ? 'Click the stops in order — one robot visits them all'
                : 'Click locations — each becomes its own task'}
      </span>
      <button className="btn btn-xs" disabled={!draft.length} onClick={() => removeDraftAt(draft.length - 1)}>
        <Undo2 size={13} /> Undo
      </button>
      <button className="btn btn-xs" disabled={!draft.length} onClick={clearDraft}>
        Clear
      </button>
      <button className="btn btn-xs btn-primary" onClick={() => setMapSelectMode(false)} title="Back to the task panel to review and send">
        Done
      </button>
    </div>
  );
}

/** Manual pose estimate / Nav2 goal for one robot: draw on the map, then confirm. */
function ManualBar() {
  const adapter = useAdapter();
  const manual = useUi(s => s.manual)!;
  const drawing = useUi(s => s.devDrawing);
  const draft = useUi(s => s.devDraft);
  const ui = useUi.getState();
  const goal = manual.tool === 'goal';
  const ros = draft ? toRosPose(draft) : null;
  const send = async () => {
    if (!draft) return;
    const pose = { x: draft.x, y: draft.y, yaw: draft.yaw };
    if (goal) await adapter.sendNavGoal?.(manual.robot, pose);
    else await adapter.setInitialPose?.(manual.robot, pose);
    ui.endManual();
  };
  return (
    <div className="select-bar manual-bar anim-drop" data-tool={manual.tool}>
      <span className="select-mode-tag">
        {manual.robot} · {goal ? 'Nav2 goal' : 'Pose estimate'}
      </span>
      <span className="select-seq">
        {drawing
          ? goal
            ? 'Press where the robot should drive to, drag toward its final heading, release.'
            : 'Press where the robot really is, drag toward the way it faces, release.'
          : ros
            ? `x ${ros.x.toFixed(2)} · y ${ros.y.toFixed(2)} · ${Math.round((ros.yaw * 180) / Math.PI)}°`
            : ''}
      </span>
      {!drawing && (
        <button className="btn btn-xs" onClick={() => ui.setDevDrawing(true)}>
          Redraw
        </button>
      )}
      <button className="btn btn-xs" onClick={() => ui.endManual()}>
        Cancel
      </button>
      {!drawing && draft && (
        <button className="btn btn-xs btn-primary" onClick={send}>
          {goal ? 'Send goal' : 'Set pose'}
        </button>
      )}
    </div>
  );
}

export function GlobalMap() {
  const map = useFleet(s => s.map);
  const graph = useGraph();
  const fleetEstop = useFleet(s => s.fleet.estop);
  const selectMode = useUi(s => s.mapSelectMode);
  const layers = useUi(s => s.layers);
  const rootRef = useRef<HTMLElement>(null);
  const svgRef = useRef<SVGSVGElement>(null);
  const scaleLine = useRef<HTMLSpanElement>(null);
  const scaleText = useRef<HTMLSpanElement>(null);
  const tipRef = useRef<HTMLDivElement>(null);
  const registry = useRef<AmrRegistry>(new Map()).current;
  const [hover, setHover] = useState<Hover>(null);

  const onCamera = useCallback((pxPerM: number) => {
    const metres = NICE_LENGTHS.find(m => m * pxPerM >= 60) ?? NICE_LENGTHS[NICE_LENGTHS.length - 1];
    if (scaleLine.current) scaleLine.current.style.width = `${metres * pxPerM}px`;
    if (scaleText.current) scaleText.current.textContent = `${metres} m`;
  }, []);

  const devDrawing = useUi(s => (s.devOpen || !!s.manual) && s.devDrawing);
  const manual = useUi(s => s.manual);
  const drawStart = useRef<{ x: number; y: number } | null>(null);
  const justDrew = useRef(false);
  const camera = useCamera(rootRef, svgRef, map, onCamera, () => {
    const u = useUi.getState();
    return (u.devOpen || !!u.manual) && u.devDrawing;
  });
  useAmrAnimation(registry, camera.robotScale);

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.key !== 'Escape' || document.querySelector('.modal')) return;
      const u = useUi.getState();
      if (u.manual) u.endManual();
      else if (u.devDrawing) u.setDevDrawing(false);
      else if (u.mapSelectMode) u.setMapSelectMode(false);
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, []);

  // RViz-style pose tool: press sets the position, dragging sets the heading.
  const onPointerDown = (e: ReactPointerEvent) => {
    const u = useUi.getState();
    if (!((u.devOpen || u.manual) && u.devDrawing) || e.button !== 0) return;
    e.preventDefault();
    const p = camera.toWorld(e.clientX, e.clientY);
    drawStart.current = p;
    svgRef.current?.setPointerCapture(e.pointerId);
    u.setDevDraft({ ...p, yaw: u.devDraft?.yaw ?? 0, src: 'map' });
  };
  const onPointerUp = () => {
    if (!drawStart.current) return;
    drawStart.current = null;
    justDrew.current = true;
    useUi.getState().setDevDrawing(false);
  };

  const onClick = (e: ReactMouseEvent) => {
    if (justDrew.current) {
      justDrew.current = false;
      return;
    }
    if (camera.wasDrag() || useUi.getState().devDrawing) return;
    const target = e.target as Element;
    const ui = useUi.getState();
    if (ui.mapSelectMode) {
      const node = target.closest('.node-patrol');
      if (node instanceof SVGElement && node.dataset.node) ui.toggleDraftNode(node.dataset.node);
      return;
    }
    const amr = target.closest('[data-amr]');
    if (amr instanceof SVGElement && amr.dataset.amr) ui.toggleSelected(amr.dataset.amr);
  };

  const onPointerMove = (e: ReactPointerEvent) => {
    const start = drawStart.current;
    if (start) {
      const p = camera.toWorld(e.clientX, e.clientY);
      if (Math.hypot(p.x - start.x, p.y - start.y) > 0.05) {
        useUi.getState().setDevDraft({ ...start, yaw: Math.atan2(p.y - start.y, p.x - start.x), src: 'map' });
      }
      return;
    }
    if (e.buttons) {
      if (hover) setHover(null);
      return;
    }
    const target = e.target as Element;
    const amr = target.closest('[data-amr]');
    const node = target.closest('[data-node]');
    const next: Hover =
      amr instanceof SVGElement && amr.dataset.amr
        ? { kind: 'amr', id: amr.dataset.amr }
        : node instanceof SVGElement && node.dataset.node && !node.classList.contains('node-waypoint')
          ? { kind: 'node', id: node.dataset.node }
          : null;
    if (next?.id !== hover?.id || next?.kind !== hover?.kind) setHover(next);
    const tip = tipRef.current;
    const root = rootRef.current;
    if (tip && root) {
      const r = root.getBoundingClientRect();
      let x = e.clientX - r.left + 14;
      let y = e.clientY - r.top + 14;
      if (x + tip.offsetWidth > r.width - 8) x -= tip.offsetWidth + 28;
      if (y + tip.offsetHeight > r.height - 8) y -= tip.offsetHeight + 28;
      tip.style.transform = `translate(${x}px, ${y}px)`;
    }
  };

  const rootClass = [
    'map-wrap',
    selectMode && 'select-mode',
    fleetEstop && 'fleet-estop',
    !layers.labels && 'hide-labels',
    !layers.paths && 'hide-paths',
    devDrawing && 'dev-drawing',
  ]
    .filter(Boolean)
    .join(' ');

  return (
    <main className={rootClass} ref={rootRef} aria-label="Global map">
      <svg
        ref={svgRef}
        className="map-svg"
        onClick={onClick}
        onPointerDown={onPointerDown}
        onPointerMove={onPointerMove}
        onPointerUp={onPointerUp}
        onPointerCancel={onPointerUp}
        onPointerLeave={() => setHover(null)}
      >
        <defs>
          <pattern id="hatch" width="0.08" height="0.08" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
            <line x1="0" y1="0" x2="0" y2="0.08" className="hatch-line" />
          </pattern>
        </defs>
        {map && graph && (
          <>
            <MapBase map={map} graph={graph} />
            <TaskRoutes graph={graph} />
            <AmrPaths registry={registry} />
            <MapNodes map={map} />
            <AmrRobots registry={registry} />
            <DevLayer />
          </>
        )}
      </svg>

      <div className="map-overlay tl">
        <div className="map-title">{map?.name ?? 'Loading map…'}</div>
        <div className="scale-bar">
          <span className="scale-line" ref={scaleLine} />
          <span ref={scaleText} />
        </div>
      </div>

      <div className="map-toolbar" role="toolbar" aria-label="Map controls">
        <button className="tool-btn" title="Zoom in" aria-label="Zoom in" onClick={() => camera.zoomBy(1 / 1.4)}>
          <Plus size={16} />
        </button>
        <button className="tool-btn" title="Zoom out" aria-label="Zoom out" onClick={() => camera.zoomBy(1.4)}>
          <Minus size={16} />
        </button>
        <button className="tool-btn" title="Fit map" aria-label="Fit map" onClick={() => camera.fit()}>
          <Maximize size={16} />
        </button>
        <span className="tool-sep" />
        <button
          className="tool-btn"
          title="Node labels"
          aria-label="Toggle node labels"
          aria-pressed={layers.labels}
          onClick={() => useUi.getState().toggleLayer('labels')}
        >
          <Tag size={16} />
        </button>
        <button
          className="tool-btn"
          title="Show all AMR routes"
          aria-label="Toggle routes of unselected AMRs"
          aria-pressed={layers.paths}
          onClick={() => useUi.getState().toggleLayer('paths')}
        >
          <Route size={16} />
        </button>
        <MapViewToggle />
      </div>

      <Legend />
      {selectMode && <SelectBar />}
      {manual && <ManualBar />}
      {devDrawing && !manual && (
        <div className="select-bar anim-drop">
          <span className="select-mode-tag">Draw pose</span>
          <span className="select-seq">Press where the robot should be, drag toward its heading, release.</span>
          <button className="btn btn-xs" onClick={() => useUi.getState().setDevDrawing(false)}>
            Cancel
          </button>
        </div>
      )}
      {fleetEstop && (
        <div className="estop-banner anim-rise" role="alert">
          <OctagonX size={16} />
          <strong>FLEET E-STOP ACTIVE</strong>
          <span>All robots halted · release from the top bar</span>
        </div>
      )}
      <div className="map-tip" ref={tipRef} hidden={!hover}>
        {hover?.kind === 'amr' && <AmrTip id={hover.id} />}
        {hover?.kind === 'node' && <NodeTip id={hover.id} />}
      </div>
      <Toasts />
    </main>
  );
}

/** 2026-12-14: TF view (real pose) <-> Graph view (robots drawn on their lane / node). Display only. */
function MapViewToggle() {
  const view = useUi(s => s.mapView);
  const graph = view === 'graph';
  return (
    <button
      className="tool-btn"
      title={graph ? 'Graph view: robots drawn on their lane / node (click for real TF pose)' : 'TF view: robots at their real localized pose (click to draw them on lanes / nodes)'}
      aria-label="Toggle TF / graph view"
      aria-pressed={graph}
      onClick={() => useUi.getState().setMapView(graph ? 'tf' : 'graph')}
    >
      {graph ? <Waypoints size={16} /> : <LocateFixed size={16} />}
    </button>
  );
}
