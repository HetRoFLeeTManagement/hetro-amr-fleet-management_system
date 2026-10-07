import { ArrowDownUp, Layers, List, MapPin, MousePointerClick, Package, PlayCircle, Route, Search, Target, X } from 'lucide-react';
import { useEffect, useMemo, useState } from 'react';
import { nodeLabel, type TaskSpec } from '../../core/models';
import { WMS_DEMO_FALLBACK, type WmsDemoTask } from '../../core/wmsDemo';
import { fleetSink, useFleet } from '../../state/fleetStore';
import { useAdapter, useNodeName } from '../../state/hooks';
import { fetchJson, useSystem } from '../../state/systemStore';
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
  { mode: 'demo', label: 'Demo tasks', icon: PlayCircle, hint: 'The demo tasks of wms_v2.py, sent exactly like running the script: one patrol request per task.' },
];

/** Item types an operator can send. The operator only says WHAT to move: each fleet adapter's capability check
 *  decides whether it bids (limo2_fleet: screw jack → pallet only), and the winner uses its own mechanism -
 *  so no handler and no quantity (always 1) in the request. Add a type here when a fleet can carry it. */
const ITEM_TYPES: { sku: string; label: string; carriedBy: string }[] = [
  { sku: 'pallet', label: 'Pallet', carriedBy: 'limo2 (screw jack)' },
];
const DELIVERY_HINT =
  'One delivery = two nodes: the robot drives to the pick-up node and loads, then to the drop-off node and unloads. ' +
  'RMF gives it only to a fleet whose mechanism can carry the item type.';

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
              {order >= 0 && mode === 'multi' && <span className="chip-order">{order + 1}</span>}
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
  const { removeDraftAt } = useUi.getState();
  const name = useNodeName();
  if (!draft.length)
    return <p className="hint">{mode === 'single' ? 'Pick one location.' : 'Pick the locations. Each one becomes a separate task.'}</p>;
  return (
    <div className="sequence">
      <ol className="seq-list">
        {draft.map((id, i) => (
          <li key={id} className="seq-item anim-rise">
            <span className="seq-idx">{i + 1}</span>
            <span className="seq-name">
              {mode === 'multi' ? `Task ${i + 1} · ` : ''}
              {name(id)}
            </span>
            <button className="icon-btn" aria-label={`Remove ${name(id)}`} onClick={() => removeDraftAt(i)}>
              <X size={14} />
            </button>
          </li>
        ))}
      </ol>
      <div className="seq-meta">
        {draft.length} location{draft.length === 1 ? '' : 's'} → {draft.length} task{draft.length === 1 ? '' : 's'}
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
          .map(t => ({ type: 'patrol', prefix: t.prefix, nodeIds: t.places.map(p => nodes.find(n => n.name === p)?.id ?? p) }))
      : draft.map(id => ({ type: 'patrol', nodeIds: [id] }));

  const review = async () => {
    if (!specs.length) return;
    const all = mode === 'demo' && demo && specs.length === demo.tasks.length;
    const ok = await confirm({
      title: specs.length === 1 ? 'Send 1 task to RMF?' : `Send ${specs.length} tasks to RMF?`,
      confirmLabel: specs.length === 1 ? 'Send task' : `Send ${specs.length} tasks`,
      body: (
        <dl className="preview">
          <dt>Mode</dt>
          <dd>{delivery ? 'Delivery (pick & place)' : info.label}{all ? ' · all (same as python3 wms_v2.py)' : ''}</dd>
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
              : 'patrol · rounds 1 · requester “wms” · one request per task'}
          </dd>
          <dt>Dispatch</dt>
          <dd>
            {delivery
              ? `RMF auctions it; only fleets that can carry “${sku}” bid (${ITEM_TYPES.find(t => t.sku === sku)?.carriedBy ?? '—'})`
              : 'RMF auctions each task between the fleets · lowest cost wins'}
          </dd>
        </dl>
      ),
    });
    if (!ok) return;
    setBusy(true);
    try {
      const origin = mode === 'demo' ? 'demo' : 'operator';
      const ids = adapter.submitTasks ? await adapter.submitTasks(specs, origin) : await Promise.all(specs.map(s => adapter.submitTask(s)));
      setTasksView('tasks');
      setFocusedTask(ids.length === 1 ? ids[0] : null);
      useUi.getState().clearDraft();
      setPicked(new Set());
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
          <div className="seg seg-3" role="tablist" aria-label="Task generation mode">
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
              <Selection />
            )}
          </>
        )}

        <div className="composer-actions">
          <button className="btn" onClick={onClose}>
            Cancel
          </button>
          <button className="btn btn-primary" disabled={!specs.length || busy} onClick={review}>
            {busy ? 'Sending…' : delivery ? 'Review & send delivery' : specs.length > 1 ? `Review & send ${specs.length} tasks` : 'Review & send'}
          </button>
        </div>
      </div>
    </section>
  );
}
