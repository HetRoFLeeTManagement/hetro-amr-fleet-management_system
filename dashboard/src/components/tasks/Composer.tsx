import { Layers, List, MapPin, MousePointerClick, PlayCircle, Search, Target, X } from 'lucide-react';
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
              {n.name}
            </button>
          );
        })}
        {!shown.length && <span className="muted">No location matches “{query}”.</span>}
      </div>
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
  const info = MODES.find(m => m.mode === mode)!;
  // Live fleet only: without the dispatcher and a fleet adapter nobody receives or bids for the tasks.
  const fms = useSystem(s => s.snap?.fms);
  const rmfDown = !!fms && !fms.dispatcher?.running;
  const noAdapters = !!fms && !rmfDown && !Object.values(fms).some(p => p.kind === 'adapter' && p.running);

  const specs: TaskSpec[] =
    mode === 'demo'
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
          <dd>{info.label}{all ? ' · all (same as python3 wms_v2.py)' : ''}</dd>
          <dt>Tasks</dt>
          <dd className="preview-list">
            {specs.map((s, i) => (
              <span key={i}>
                {s.prefix ?? `#${i + 1}`}: {s.nodeIds.map(name).join(' → ')}
              </span>
            ))}
          </dd>
          <dt>Request</dt>
          <dd>patrol · rounds 1 · requester “wms” · one request per task</dd>
          <dt>Dispatch</dt>
          <dd>RMF auctions each task between the fleets · lowest cost wins</dd>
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
        <div className="seg seg-3" role="tablist" aria-label="Task generation mode">
          {MODES.map(m => (
            <button key={m.mode} className="seg-btn" role="tab" aria-selected={mode === m.mode} onClick={() => setComposeMode(m.mode)}>
              <m.icon size={14} /> {m.label}
            </button>
          ))}
        </div>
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
                <p>{mode === 'single' ? 'Click a location on the map. Clicking another one replaces it.' : 'Click locations on the map; each becomes its own task. Click again to remove.'}</p>
              </div>
            ) : (
              <WaypointPicker />
            )}
            <Selection />
          </>
        )}

        <div className="composer-actions">
          <button className="btn" onClick={onClose}>
            Cancel
          </button>
          <button className="btn btn-primary" disabled={!specs.length || busy} onClick={review}>
            {busy ? 'Sending…' : specs.length > 1 ? `Review & send ${specs.length} tasks` : 'Review & send'}
          </button>
        </div>
      </div>
    </section>
  );
}
