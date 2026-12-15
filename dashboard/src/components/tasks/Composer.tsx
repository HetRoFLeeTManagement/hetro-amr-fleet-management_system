import { ArrowDown, ArrowDownUp, ArrowUp, Bookmark, FolderOpen, Layers, List, MapPin, MousePointerClick, Package, PlayCircle, Route, Save, Search, Target, Trash, Waypoints, X } from 'lucide-react';
import { useEffect, useMemo, useState } from 'react';
import { nodeLabel, type TaskSpec } from '../../core/models';
import { WMS_DEMO_FALLBACK, type WmsDemoTask } from '../../core/wmsDemo';
import { fleetSink, useFleet } from '../../state/fleetStore';
import { useAdapter, useNodeName } from '../../state/hooks';
import { fetchJson, systemCall, useSystem } from '../../state/systemStore';
import { useUi, type ComposeMode } from '../../state/uiStore';
import { useConfirm } from '../common/Confirm';

const MODES: { mode: ComposeMode; label: string; icon: typeof Target; hint: string }[] = [
  { mode: 'single', label: 'Single location', icon: Target, hint: 'One location → one task → one robot executes it.' },
  {
    mode: 'multi',
    label: 'Multiple locations',
    icon: Layers,
    hint: 'Every location you pick becomes its own task (N locations = N tasks). RMF auctions each one separately, so you can watch fleet-wise bidding and allocation.',
  },
  {
    mode: 'route',
    label: 'One task, many stops',
    icon: Waypoints,
    hint: 'All picked locations form ONE patrol task: RMF gives the whole task to a single robot, which visits the stops in this order.',
  },
  { mode: 'saved', label: 'Saved sets', icon: Bookmark, hint: 'Task sets you saved. Pick one and send it with one button — e.g. 40 locations as 40 tasks, or a route as one task.' },
  { mode: 'demo', label: 'Demo tasks', icon: PlayCircle, hint: 'The demo tasks of wms_v2.py, sent exactly like running the script: one patrol request per task.' },
];

// ---- saved task sets (stored on the hub laptop by the control server: ~/ros2_fleet/dashboard_data/task_presets.json)
export interface TaskPreset {
  id: string;
  name: string;
  /** each: one patrol task per place · route: ONE patrol task visiting all places in order */
  kind: 'each' | 'route';
  places: string[];
  savedAt: number;
}
const PRESETS_EVENT = 'fms-presets-changed';
function usePresets() {
  const [list, setList] = useState<TaskPreset[] | null>(null);
  const [error, setError] = useState('');
  useEffect(() => {
    const load = () =>
      fetchJson<{ presets: TaskPreset[] }>('presets')
        .then(d => {
          setList(d.presets);
          setError('');
        })
        .catch(e => setError((e as Error).message));
    load();
    window.addEventListener(PRESETS_EVENT, load);
    return () => window.removeEventListener(PRESETS_EVENT, load);
  }, []);
  return { list, error };
}
const presetsChanged = () => window.dispatchEvent(new Event(PRESETS_EVENT));
const presetSize = (p: TaskPreset) => (p.kind === 'each' ? `${p.places.length} task${p.places.length === 1 ? '' : 's'}` : `1 task · ${p.places.length} stops`);

/** Save the current pick as a named set (multiple → "each", route → "route"). */
function SaveSet() {
  const draft = useUi(s => s.draft);
  const mode = useUi(s => s.composeMode);
  const nodes = useFleet(s => s.map?.nodes ?? []);
  const [name, setName] = useState('');
  const [busy, setBusy] = useState(false);
  if (!draft.length || (mode !== 'multi' && mode !== 'route')) return null;
  const save = async () => {
    setBusy(true);
    try {
      const places = draft.map(id => nodes.find(n => n.id === id)?.name ?? id);
      const r = await systemCall<{ text: string }>('presets', { name: name.trim(), kind: mode === 'route' ? 'route' : 'each', places });
      fleetSink.event({ level: 'ok', message: r.text, at: Date.now() });
      setName('');
      presetsChanged();
    } catch (e) {
      fleetSink.event({ level: 'err', message: `Set not saved: ${(e as Error).message}`, at: Date.now() });
    } finally {
      setBusy(false);
    }
  };
  return (
    <div className="save-set">
      <input
        value={name}
        onChange={e => setName(e.target.value)}
        onKeyDown={e => e.key === 'Enter' && name.trim() && save()}
        placeholder={mode === 'route' ? 'Name this route, e.g. Aisle round' : `Name these ${draft.length} tasks, e.g. Morning patrol`}
        maxLength={60}
        aria-label="Name of the task set"
      />
      <button className="btn btn-sm" disabled={!name.trim() || busy} onClick={save} title="Saved on the hub laptop — every browser sees it under Saved sets">
        <Save size={14} /> Save set
      </button>
    </div>
  );
}

/** Saved mode: pick a set to send; load it to edit; delete. */
function SavedSets({ picked, setPicked, presets }: { picked: string | null; setPicked: (id: string | null) => void; presets: ReturnType<typeof usePresets> }) {
  const confirm = useConfirm();
  const nodes = useFleet(s => s.map?.nodes ?? []);
  const names = useMemo(() => new Set(nodes.map(n => n.name)), [nodes]);
  const { list, error } = presets;
  if (error) return <div className="note" data-tone="err">Saved sets not available: {error}</div>;
  if (!list) return <p className="hint">Loading saved sets…</p>;
  if (!list.length)
    return <p className="hint">No saved sets yet. Pick locations in “Multiple locations” or “One task, many stops”, then use “Save set”.</p>;
  const load = (p: TaskPreset) => {
    const ui = useUi.getState();
    ui.setComposeMode(p.kind === 'route' ? 'route' : 'multi');
    useUi.setState({ draft: p.places.map(n => nodes.find(x => x.name === n)?.id).filter((x): x is string => !!x) });
  };
  const del = async (p: TaskPreset) => {
    if (!(await confirm({ title: `Delete the set “${p.name}”?`, confirmLabel: 'Delete', danger: true, body: <p>{presetSize(p)}: {p.places.join(', ')}</p> }))) return;
    try {
      await systemCall('presets/delete', { id: p.id });
      if (picked === p.id) setPicked(null);
      presetsChanged();
    } catch (e) {
      fleetSink.event({ level: 'err', message: (e as Error).message, at: Date.now() });
    }
  };
  return (
    <ul className="preset-list">
      {[...list]
        .sort((a, b) => a.name.localeCompare(b.name, undefined, { numeric: true }))
        .map(p => {
          const unknown = p.places.filter(n => !names.has(n));
          return (
            <li key={p.id} className={`preset${picked === p.id ? ' picked' : ''}${unknown.length ? ' bad' : ''}`}>
              <label className="preset-main" title={unknown.length ? `Not in the nav graph: ${unknown.join(', ')}` : undefined}>
                <input type="radio" name="preset" checked={picked === p.id} onChange={() => setPicked(p.id)} disabled={unknown.length > 0} />
                <span className="preset-name">{p.name}</span>
                <span className="pill" data-tone={p.kind === 'route' ? 'info' : 'idle'}>{presetSize(p)}</span>
              </label>
              <span className="preset-places">
                {p.places.map(n => (/^\d+$/.test(n) ? `WP ${n}` : n)).join(p.kind === 'route' ? ' → ' : ', ')}
                {unknown.length > 0 && <span className="demo-warn"> · {unknown.length} not in graph</span>}
              </span>
              <span className="preset-actions">
                <button className="btn-link" onClick={() => load(p)} title="Open it in the editor to change it (save again under the same name to replace it)">
                  <FolderOpen size={12} /> Edit
                </button>
                <button className="btn-link danger" onClick={() => del(p)}>
                  <Trash size={12} /> Delete
                </button>
              </span>
            </li>
          );
        })}
    </ul>
  );
}

/** Item types an operator can send. The operator only says WHAT to move: each fleet adapter's capability check
 *  decides whether it bids (limo2_fleet: screw jack → pallet only), and the winner uses its own mechanism -
 *  so no handler and no quantity (always 1) in the request. Add a type here when a fleet can carry it. */
const ITEM_TYPES: { sku: string; label: string; carriedBy: string }[] = [
  { sku: 'pallet', label: 'Pallet / shelf', carriedBy: 'limo2 (AprilTag dock under the shelf + screw jack)' },
];
const DELIVERY_HINT =
  'One delivery = two nodes: the robot drives to the pick-up node, docks under the shelf and lifts it, carries it ' +
  "to the drop-off node, lowers it and reverses out. Pick-up = the shelf's staging node (0.7-0.8 m in front of " +
  'its legs). RMF gives it only to a fleet whose mechanism can carry the item type.';

function WaypointPicker() {
  const map = useFleet(s => s.map);
  const draft = useUi(s => s.draft);
  const mode = useUi(s => s.composeMode);
  const toggle = useUi(s => s.toggleDraftNode);
  const setHover = useUi(s => s.setHoverNode);
  const [query, setQuery] = useState('');
  const nodes = useMemo(
    () =>
      (map?.nodes ?? [])
        .filter(n => n.kind === 'patrol')
        .sort((a, b) => a.name.localeCompare(b.name, undefined, { numeric: true })),
    [map],
  );
  const q = query.trim().toLowerCase();
  const shown = q ? nodes.filter(n => n.name.toLowerCase().includes(q)) : nodes;

  return (
    <div className="picker">
      <label className="search">
        <Search size={14} />
        <input value={query} onChange={e => setQuery(e.target.value)} placeholder={`Search ${nodes.length} locations`} />
      </label>
      <div className="chips" role="listbox" aria-label="Locations" aria-multiselectable={mode === 'multi'}>
        {shown.map(n => {
          const order = draft.indexOf(n.id);
          return (
            <button
              key={n.id}
              className="chip"
              role="option"
              aria-selected={order >= 0}
              title={nodeLabel(n)}
              onClick={() => toggle(n.id)}
              onMouseEnter={() => setHover(n.id)}
              onMouseLeave={() => setHover(null)}
            >
              {order >= 0 && (mode === 'multi' || mode === 'route') && <span className="chip-order">{order + 1}</span>}
              {order >= 0 && mode === 'delivery' && <span className="chip-order">{order === 0 ? 'P' : 'D'}</span>}
              {n.name}
            </button>
          );
        })}
        {!shown.length && <span className="muted">No location matches “{query}”.</span>}
      </div>
    </div>
  );
}

/** Delivery: the two stops, in order. */
function DeliverySelection() {
  const draft = useUi(s => s.draft);
  const { removeDraftAt, moveDraft } = useUi.getState();
  const name = useNodeName();
  const rows: [string, string | undefined][] = [
    ['Pick-up', draft[0]],
    ['Drop-off', draft[1]],
  ];
  return (
    <div className="sequence">
      <ol className="seq-list">
        {rows.map(([label, id], i) => (
          <li key={label} className="seq-item anim-rise">
            <span className="seq-idx">{i === 0 ? 'P' : 'D'}</span>
            <span className="seq-name">
              {label} · {id ? name(id) : <span className="muted">pick a node</span>}
            </span>
            {id && (
              <button className="icon-btn" aria-label={`Remove ${label.toLowerCase()} ${name(id)}`} onClick={() => removeDraftAt(i)}>
                <X size={14} />
              </button>
            )}
          </li>
        ))}
      </ol>
      <div className="seq-meta">
        {draft.length === 2 ? (
          <button className="btn-link" onClick={() => moveDraft(0, 1)}>
            <ArrowDownUp size={12} /> Swap pick-up and drop-off
          </button>
        ) : draft.length === 1 ? (
          'Now pick the drop-off node.'
        ) : (
          'First pick = pick-up node, second = drop-off node.'
        )}
      </div>
    </div>
  );
}

function PayloadForm({ sku, setSku }: { sku: string; setSku: (s: string) => void }) {
  const item = ITEM_TYPES.find(t => t.sku === sku);
  return (
    <div className="delivery-form">
      <label>
        <span>Payload</span>
        <select value={sku} onChange={e => setSku(e.target.value)}>
          {ITEM_TYPES.map(t => (
            <option key={t.sku} value={t.sku}>
              {t.label}
            </option>
          ))}
        </select>
      </label>
      {item && <p className="hint">Carried by: {item.carriedBy}</p>}
    </div>
  );
}

/** What will be sent: one row per task. */
function Selection() {
  const draft = useUi(s => s.draft);
  const mode = useUi(s => s.composeMode);
  const { removeDraftAt, moveDraft } = useUi.getState();
  const name = useNodeName();
  const route = mode === 'route';
  if (!draft.length)
    return (
      <p className="hint">
        {mode === 'single' ? 'Pick one location.' : route ? 'Pick the stops in the order the robot should visit them.' : 'Pick the locations. Each one becomes a separate task.'}
      </p>
    );
  return (
    <div className="sequence">
      <ol className="seq-list">
        {draft.map((id, i) => (
          <li key={id} className="seq-item anim-rise">
            <span className="seq-idx">{i + 1}</span>
            <span className="seq-name">
              {mode === 'multi' ? `Task ${i + 1} · ` : route ? `Stop ${i + 1} · ` : ''}
              {name(id)}
            </span>
            {route && (
              <>
                <button className="icon-btn" aria-label={`Move ${name(id)} earlier`} disabled={i === 0} onClick={() => moveDraft(i, -1)}>
                  <ArrowUp size={13} />
                </button>
                <button className="icon-btn" aria-label={`Move ${name(id)} later`} disabled={i === draft.length - 1} onClick={() => moveDraft(i, 1)}>
                  <ArrowDown size={13} />
                </button>
              </>
            )}
            <button className="icon-btn" aria-label={`Remove ${name(id)}`} onClick={() => removeDraftAt(i)}>
              <X size={14} />
            </button>
          </li>
        ))}
      </ol>
      <div className="seq-meta">
        {route
          ? `${draft.length} stop${draft.length === 1 ? '' : 's'} → 1 task for one robot`
          : `${draft.length} location${draft.length === 1 ? '' : 's'} → ${draft.length} task${draft.length === 1 ? '' : 's'}`}
      </div>
    </div>
  );
}

function useDemoTasks() {
  const [list, setList] = useState<{ tasks: WmsDemoTask[]; source: string } | null>(null);
  useEffect(() => {
    let live = true;
    fetchJson<{ script: string; tasks: WmsDemoTask[] }>('wms/demo')
      .then(d => live && setList({ tasks: d.tasks, source: d.script }))
      .catch(() => live && setList({ tasks: WMS_DEMO_FALLBACK, source: 'built-in copy of wms_v2.py' }));
    return () => {
      live = false;
    };
  }, []);
  return list;
}

function DemoPicker({ picked, setPicked, list }: { picked: Set<string>; setPicked: (s: Set<string>) => void; list: ReturnType<typeof useDemoTasks> }) {
  const map = useFleet(s => s.map);
  const names = useMemo(() => new Set((map?.nodes ?? []).map(n => n.name)), [map]);
  if (!list) return <p className="hint">Loading the demo tasks…</p>;
  const toggle = (p: string) => {
    const next = new Set(picked);
    next.has(p) ? next.delete(p) : next.add(p);
    setPicked(next);
  };
  return (
    <div className="demo-list">
      <div className="demo-head">
        <span className="muted" title={list.source}>
          {list.tasks.length} tasks from {list.source.split('/').pop()}
        </span>
        <button className="btn-link" onClick={() => setPicked(new Set(list.tasks.map(t => t.prefix)))}>
          All
        </button>
        <button className="btn-link" onClick={() => setPicked(new Set())}>
          None
        </button>
      </div>
      <ul className="demo-rows">
        {list.tasks.map(t => {
          const unknown = t.places.filter(p => !names.has(p));
          return (
            <li key={t.prefix}>
              <label className={`demo-row${unknown.length ? ' bad' : ''}`} title={unknown.length ? `Not in the nav graph: ${unknown.join(', ')} — RMF will reject it` : undefined}>
                <input type="checkbox" checked={picked.has(t.prefix)} onChange={() => toggle(t.prefix)} />
                <span className="demo-prefix">{t.prefix}</span>
                <span className="demo-places">{t.places.map(p => (/^\d+$/.test(p) ? `WP ${p}` : p)).join(' → ')}</span>
                {unknown.length > 0 && <span className="demo-warn">not in graph</span>}
              </label>
            </li>
          );
        })}
      </ul>
    </div>
  );
}

export function Composer({ onClose }: { onClose: () => void }) {
  const adapter = useAdapter();
  const confirm = useConfirm();
  const mode = useUi(s => s.composeMode);
  const mapMode = useUi(s => s.mapSelectMode);
  const draft = useUi(s => s.draft);
  const { setMapSelectMode, setComposeMode, setFocusedTask, setTasksView } = useUi.getState();
  const name = useNodeName();
  const nodes = useFleet(s => s.map?.nodes ?? []);
  const demo = useDemoTasks();
  const [picked, setPicked] = useState<Set<string>>(new Set());
  const presets = usePresets();
  const [pickedSet, setPickedSet] = useState<string | null>(null);
  const preset = mode === 'saved' ? presets.list?.find(p => p.id === pickedSet) : undefined;
  const idOf = (place: string) => nodes.find(n => n.name === place)?.id ?? place;
  const [busy, setBusy] = useState(false);
  const [sku, setSku] = useState(ITEM_TYPES[0].sku);
  const delivery = mode === 'delivery';
  const lastPatrolMode = useState<ComposeMode>('single');
  const info = MODES.find(m => m.mode === mode) ?? { label: 'Delivery', hint: DELIVERY_HINT };

  // Live fleet only: without the dispatcher and a fleet adapter nobody receives or bids for the tasks.
  const fms = useSystem(s => s.snap?.fms);
  const rmfDown = !!fms && !fms.dispatcher?.running;
  const noAdapters = !!fms && !rmfDown && !Object.values(fms).some(p => p.kind === 'adapter' && p.running);

  const specs: TaskSpec[] = delivery
    ? draft.length === 2
      ? [{ type: 'delivery', nodeIds: draft, payload: { sku, quantity: 1 } }]
      : []
    : mode === 'demo'
      ? (demo?.tasks ?? [])
          .filter(t => picked.has(t.prefix))
          .map(t => ({ type: 'patrol', prefix: t.prefix, nodeIds: t.places.map(idOf) }))
      : mode === 'saved'
        ? !preset
          ? []
          : preset.kind === 'route'
            ? [{ type: 'patrol', prefix: 'route', nodeIds: preset.places.map(idOf) }]
            : preset.places.map(p => ({ type: 'patrol', nodeIds: [idOf(p)] }))
        : mode === 'route'
          ? draft.length
            ? [{ type: 'patrol', prefix: 'route', nodeIds: draft }]
            : []
          : draft.map(id => ({ type: 'patrol', nodeIds: [id] }));
  const isRoute = mode === 'route' || preset?.kind === 'route';

  const review = async () => {
    if (!specs.length) return;
    const all = mode === 'demo' && demo && specs.length === demo.tasks.length;
    const ok = await confirm({
      title: specs.length === 1 ? 'Send 1 task to RMF?' : `Send ${specs.length} tasks to RMF?`,
      confirmLabel: specs.length === 1 ? 'Send task' : `Send ${specs.length} tasks`,
      body: (
        <dl className="preview">
          <dt>Mode</dt>
          <dd>
            {delivery ? 'Delivery (pick & place)' : preset ? `Saved set “${preset.name}” (${presetSize(preset)})` : info.label}
            {all ? ' · all (same as python3 wms_v2.py)' : ''}
          </dd>
          <dt>Tasks</dt>
          <dd className="preview-list">
            {specs.map((s, i) => (
              <span key={i}>
                {s.prefix ?? `#${i + 1}`}: {s.type === 'delivery' ? `pick-up ${name(s.nodeIds[0])} → drop-off ${name(s.nodeIds[1])}` : s.nodeIds.map(name).join(' → ')}
              </span>
            ))}
          </dd>
          <dt>Request</dt>
          <dd>
            {delivery
              ? `delivery · payload “${sku}” · requester “wms”`
              : isRoute
                ? `patrol · rounds 1 · requester “wms” · ONE request visiting ${specs[0]?.nodeIds.length ?? 0} places in order`
                : 'patrol · rounds 1 · requester “wms” · one request per task'}
          </dd>
          <dt>Dispatch</dt>
          <dd>
            {delivery
              ? `RMF auctions it; only fleets that can carry “${sku}” bid (${ITEM_TYPES.find(t => t.sku === sku)?.carriedBy ?? '—'})`
              : isRoute
                ? 'RMF auctions the whole route as one task · the winning robot drives all stops'
                : 'RMF auctions each task between the fleets · lowest cost wins'}
          </dd>
        </dl>
      ),
    });
    if (!ok) return;
    setBusy(true);
    try {
      const origin = mode === 'demo' ? 'demo' : 'operator';
      if (specs.length > 50) throw new Error('at most 50 tasks per batch');
      const ids = adapter.submitTasks ? await adapter.submitTasks(specs, origin) : await Promise.all(specs.map(s => adapter.submitTask(s)));
      setTasksView('tasks');
      setFocusedTask(ids.length === 1 ? ids[0] : null);
      useUi.getState().clearDraft();
      setPicked(new Set());
      setPickedSet(null);
      onClose();
    } catch (err) {
      fleetSink.event({ level: 'err', message: `Tasks not sent: ${err instanceof Error ? err.message : String(err)}`, at: Date.now() });
    } finally {
      setBusy(false);
    }
  };

  return (
    <section className="composer anim-rise">
      <div className="composer-inner">
        <div className="composer-head">
          <h3>New task</h3>
          <button className="icon-btn" aria-label="Close" onClick={onClose}>
            <X size={16} />
          </button>
        </div>
        <div className="seg" role="tablist" aria-label="Task type">
          <button
            className="seg-btn"
            role="tab"
            aria-selected={!delivery}
            onClick={() => delivery && setComposeMode(lastPatrolMode[0])}
          >
            <Route size={14} /> Patrol
          </button>
          <button
            className="seg-btn"
            role="tab"
            aria-selected={delivery}
            onClick={() => {
              if (!delivery) lastPatrolMode[1](mode);
              setComposeMode('delivery');
            }}
          >
            <Package size={14} /> Delivery
          </button>
        </div>
        {!delivery && (
          <div className="seg seg-modes" role="tablist" aria-label="Task generation mode">
            {MODES.map(m => (
              <button key={m.mode} className="seg-btn" role="tab" aria-selected={mode === m.mode} onClick={() => setComposeMode(m.mode)}>
                <m.icon size={14} /> {m.label}
              </button>
            ))}
          </div>
        )}
        <p className="hint mode-hint">{info.hint}</p>
        {rmfDown && (
          <div className="note" data-tone="err">
            RMF is not running — tasks would not be dispatched. Start it in Fleet control (header) → Start RMF.
          </div>
        )}
        {noAdapters && (
          <div className="note" data-tone="warn">
            No fleet adapter is running — the dispatcher would get no bids. Start RMF for the robots that are online in Fleet control.
          </div>
        )}

        {mode === 'demo' ? (
          <DemoPicker picked={picked} setPicked={setPicked} list={demo} />
        ) : mode === 'saved' ? (
          <SavedSets picked={pickedSet} setPicked={setPickedSet} presets={presets} />
        ) : (
          <>
            <div className="seg" role="tablist" aria-label="How to pick locations">
              <button className="seg-btn" role="tab" aria-selected={!mapMode} onClick={() => setMapSelectMode(false)}>
                <List size={14} /> From list
              </button>
              <button className="seg-btn" role="tab" aria-selected={mapMode} onClick={() => setMapSelectMode(true)}>
                <MapPin size={14} /> On the map
              </button>
            </div>
            {mapMode ? (
              <div className="map-hint">
                <MousePointerClick size={18} />
                <p>
                  {delivery
                    ? 'Click the pick-up node, then the drop-off node. A third click replaces the drop-off.'
                    : mode === 'single'
                      ? 'Click a location on the map. Clicking another one replaces it.'
                      : mode === 'route'
                        ? 'Click the stops on the map in visiting order. Click again to remove.'
                        : 'Click locations on the map; each becomes its own task. Click again to remove.'}
                </p>
              </div>
            ) : (
              <WaypointPicker />
            )}
            {delivery ? (
              <>
                <DeliverySelection />
                <PayloadForm sku={sku} setSku={setSku} />
              </>
            ) : (
              <>
                <Selection />
                <SaveSet />
              </>
            )}
          </>
        )}

        <div className="composer-actions">
          <button className="btn" onClick={onClose}>
            Cancel
          </button>
          <button className="btn btn-primary" disabled={!specs.length || busy} onClick={review}>
            {busy
              ? 'Sending…'
              : delivery
                ? 'Review & send delivery'
                : isRoute
                  ? 'Review & send route (1 task)'
                  : specs.length > 1
                    ? `Review & send ${specs.length} tasks`
                    : 'Review & send'}
          </button>
        </div>
      </div>
    </section>
  );
}
