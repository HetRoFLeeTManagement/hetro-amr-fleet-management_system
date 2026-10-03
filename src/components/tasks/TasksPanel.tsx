import { ArrowDown, ArrowUp, List, MapPin, MousePointerClick, Plus, Search, Trophy, X } from 'lucide-react';
import { memo, useEffect, useMemo, useRef, useState, type ReactNode } from 'react';
import { useShallow } from 'zustand/react/shallow';
import { TASK_STAGES, TERMINAL_TASK, TONE, TaskStatus as T, nodeLabel, stageIndex, type Task, type Tone } from '../../core/models';
import { useFleet } from '../../state/fleetStore';
import { useNodeName } from '../../state/hooks';
import { useUi } from '../../state/uiStore';
import { StatusPill } from '../common/StatusPill';
import { usePatrolLength, useTaskPreview } from './useTaskPreview';

const LINGER_MS = 12_000;

// ── Composer ──────────────────────────────────────────────────────────────

function WaypointPicker() {
  const map = useFleet(s => s.map);
  const draft = useUi(s => s.draft);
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
        <input value={query} onChange={e => setQuery(e.target.value)} placeholder={`Search ${nodes.length} waypoints`} />
      </label>
      <div className="chips" role="listbox" aria-label="Waypoints" aria-multiselectable="true">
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
              {order >= 0 && <span className="chip-order">{order + 1}</span>}
              {n.name}
            </button>
          );
        })}
        {!shown.length && <span className="muted">No waypoint matches “{query}”.</span>}
      </div>
    </div>
  );
}

function Sequence() {
  const draft = useUi(s => s.draft);
  const { moveDraft, removeDraftAt } = useUi.getState();
  const name = useNodeName();
  const len = usePatrolLength()(draft);
  if (!draft.length) return <p className="hint">Select one or more waypoints. They are visited in the order you pick them.</p>;
  return (
    <div className="sequence">
      <ol className="seq-list">
        {draft.map((id, i) => (
            <li key={id} className="seq-item anim-rise">
              <span className="seq-idx">{i + 1}</span>
              <span className="seq-name">{name(id)}</span>
              <button className="icon-btn" aria-label={`Move ${name(id)} up`} disabled={i === 0} onClick={() => moveDraft(i, -1)}>
                <ArrowUp size={14} />
              </button>
              <button className="icon-btn" aria-label={`Move ${name(id)} down`} disabled={i === draft.length - 1} onClick={() => moveDraft(i, 1)}>
                <ArrowDown size={14} />
              </button>
              <button className="icon-btn" aria-label={`Remove ${name(id)}`} onClick={() => removeDraftAt(i)}>
                <X size={14} />
              </button>
            </li>
          ))}
      </ol>
      <div className="seq-meta">
        {draft.length} stop{draft.length === 1 ? '' : 's'}
        {len ? ` · ≈ ${len.toFixed(1)} m between stops` : ''}
      </div>
    </div>
  );
}

function Composer({ onClose }: { onClose: () => void }) {
  const mapMode = useUi(s => s.mapSelectMode);
  const hasDraft = useUi(s => s.draft.length > 0);
  const { setMapSelectMode } = useUi.getState();
  const preview = useTaskPreview();
  return (
    <section className="composer anim-rise">
      <div className="composer-inner">
        <div className="composer-head">
          <h3>New patrol task</h3>
          <button className="icon-btn" aria-label="Close" onClick={onClose}>
            <X size={16} />
          </button>
        </div>
        <div className="seg" role="tablist" aria-label="How to pick waypoints">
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
            <p>Click waypoints on the map in the order the robot should visit them. Click again to remove.</p>
          </div>
        ) : (
          <WaypointPicker />
        )}
        <Sequence />
        <div className="composer-actions">
          <button className="btn" onClick={onClose}>
            Cancel
          </button>
          <button className="btn btn-primary" disabled={!hasDraft} onClick={preview}>
            Review &amp; create
          </button>
        </div>
      </div>
    </section>
  );
}

// ── Live tasks ────────────────────────────────────────────────────────────

function useAmrMeta() {
  const amrs = useFleet(s => s.amrs);
  return (id: string | null) => {
    const a = id ? amrs[id] : undefined;
    return { name: a?.name ?? id ?? '—', color: a?.color ?? 'var(--idle)' };
  };
}

function useFleetLabel() {
  const fleets = useFleet(s => s.fleet.fleets);
  return (name: string | null) => fleets.find(f => f.name === name)?.label ?? name ?? '—';
}

const Dot = ({ color }: { color: string }) => <span className="robot-dot" style={{ ['--amr' as string]: color }} />;

function Stepper({ task }: { task: Task }) {
  const maxRef = useRef(-1);
  const idx = stageIndex(task.status);
  maxRef.current = Math.max(maxRef.current, idx);
  const reached = maxRef.current;
  const halted = task.status === T.CANCELLED || task.status === T.FAILED;
  const complete = task.status === T.COMPLETED;
  return (
    <ol className="stepper" aria-label="Task lifecycle">
      {TASK_STAGES.map((st, i) => {
        const cls = complete || i < reached ? 'done' : !halted && i === idx ? 'current' : halted && i === Math.max(0, reached) ? 'halted' : '';
        return (
          <li key={st.status} className={`step ${cls}`} title={st.label} aria-current={cls === 'current' ? 'step' : undefined}>
            <span className="step-dot" />
            <span className="step-label">{st.short}</span>
          </li>
        );
      })}
    </ol>
  );
}

function Allocation({ task }: { task: Task }) {
  const label = useFleetLabel();
  const n = task.participants.filter(p => p.eligible).length;
  return (
    <>
      <div className="phase-title">
        Allocation <span className="muted">{n} of {task.participants.length} fleets can bid</span>
      </div>
      <ul className="rows">
        {task.participants.map((p, i) => (
          <li key={p.fleet} className={`row anim-rise ${p.eligible ? 'ok' : 'out'}`} style={{ animationDelay: `${i * 100}ms` }}>
            <span className="row-name">{label(p.fleet)}</span>
            <span className="row-note" title={p.reason}>{p.reason}</span>
          </li>
        ))}
      </ul>
    </>
  );
}

function Bidding({ task }: { task: Task }) {
  const label = useFleetLabel();
  const meta = useAmrMeta();
  const submitted = task.bids.filter(b => b.state === 'submitted');
  const max = Math.max(1, ...submitted.map(b => b.cost!));
  const best = submitted.length ? Math.min(...submitted.map(b => b.cost!)) : null;
  return (
    <>
      <div className="phase-title">
        Fleet bids <span className="muted">{submitted.length}/{task.bids.length} in · lowest cost wins</span>
      </div>
      <div className="bids">
        {task.bids.map(b => {
          const m = meta(b.amrId);
          const leading = b.state === 'submitted' && b.cost === best;
          return (
            <div key={b.fleet} className={`bid ${b.state}${leading ? ' leading' : ''}`} style={{ ['--amr' as string]: m.color }}>
              <span className="bid-fleet">{label(b.fleet)}</span>
              <span className="bid-robot">{b.amrId ? <><Dot color={m.color} />{m.name}</> : '…'}</span>
              <span className="bid-bar">
                <span className="bid-fill" style={{ width: b.state === 'submitted' ? `${20 + 80 * (b.cost! / max)}%` : '0%' }} />
              </span>
              <span className="bid-val">{b.state === 'submitted' ? b.cost!.toFixed(0) : b.state === 'pending' ? 'bidding…' : 'no bid'}</span>
            </div>
          );
        })}
      </div>
    </>
  );
}

const WIN_TEXT: Partial<Record<T, string>> = {
  AWARDED: 'Allocated',
  DISPATCHED: 'Route sent to robot',
  EXECUTING: 'Patrolling',
  COMPLETED: 'Completed',
};

function Winner({ task, detailed }: { task: Task; detailed: boolean }) {
  const meta = useAmrMeta();
  const label = useFleetLabel();
  const w = meta(task.winnerId);
  const bid = task.bids.find(b => b.fleet === task.winnerFleet);
  const runner = task.bids.filter(b => b.state === 'submitted' && b.fleet !== task.winnerFleet).sort((a, b) => a.cost! - b.cost!)[0];
  const tone: Tone = task.paused ? 'err' : TONE[task.status];
  const pct = (task.progress.visited / Math.max(1, task.progress.total)) * 100;
  return (
    <>
      <div className="winner" style={{ ['--amr' as string]: w.color }}>
        <Trophy size={15} className="winner-icon" />
        <span className="winner-text">
          <b>{w.name}</b> <span className="muted">· {label(task.winnerFleet)} fleet won</span>
        </span>
        {detailed && bid?.cost != null && <span className="winner-cost">cost {bid.cost.toFixed(0)}</span>}
      </div>
      {detailed && runner && (
        <div className="runner muted">
          Next best: {label(runner.fleet)} ({meta(runner.amrId).name}) · {runner.cost!.toFixed(0)}
        </div>
      )}
      <div className="progress-row">
        <span className="progress-label" data-tone={tone}>
          {task.paused ? 'Paused · robot E-STOP' : WIN_TEXT[task.status] ?? task.status}
        </span>
        <span className="progress">
          <span className="progress-fill" style={{ width: `${pct}%` }} />
        </span>
        <span className="progress-text">
          {task.progress.visited}/{task.progress.total}
        </span>
      </div>
    </>
  );
}

function PhaseBody({ task, focused }: { task: Task; focused: boolean }) {
  const meta = useAmrMeta();
  let key: string;
  let body: ReactNode;
  switch (task.status) {
    case T.CREATED:
      key = 'created';
      body = (
        <div className="note" data-tone="info">
          <span className="spinner" /> Submitted · opening allocation
        </div>
      );
      break;
    case T.QUEUED:
      key = 'queued';
      body = (
        <div className="note" data-tone="warn">
          Queued · {task.note || 'waiting for a robot'}
        </div>
      );
      break;
    case T.ALLOCATING:
      key = 'alloc';
      body = <Allocation task={task} />;
      break;
    case T.BIDDING:
      key = 'bid';
      body = <Bidding task={task} />;
      break;
    case T.CANCELLED:
    case T.FAILED:
      key = 'closed';
      body = (
        <div className="note" data-tone="idle">
          {task.status === T.CANCELLED ? 'Cancelled' : 'Failed'} · {task.note}
          {task.winnerId && ` · was on ${meta(task.winnerId).name}`}
        </div>
      );
      break;
    default:
      key = 'win';
      body = <Winner task={task} detailed={focused || task.status === T.AWARDED} />;
  }
  return (
    <div key={key} className="phase anim-rise">
      {body}
    </div>
  );
}

const TaskCard = memo(function TaskCard({ task }: { task: Task }) {
  const focused = useUi(s => s.focusedTaskId === task.id);
  const setFocused = useUi(s => s.setFocusedTask);
  const name = useNodeName();
  const toggle = () => setFocused(focused ? null : task.id);
  const done = TERMINAL_TASK.has(task.status);
  return (
    <article
      className={`task anim-rise${focused ? ' focused' : ''}${done ? ' done' : ''}`}
      data-tone={task.paused ? 'err' : TONE[task.status]}
      tabIndex={0}
      aria-label={`Task ${task.label}, ${task.status}`}
      onClick={e => {
        if (!(e.target as HTMLElement).closest('button')) toggle();
      }}
      onKeyDown={e => {
        if (e.key === 'Enter' || e.key === ' ') {
          e.preventDefault();
          toggle();
        }
      }}
    >
      <div className="task-head">
        <span className="task-id">{task.label}</span>
        <span className="task-kind">Patrol{task.origin === 'demo' ? ' · demo' : ''}</span>
        <StatusPill status={task.paused ? 'PAUSED' : task.status} />
      </div>
      <div className="task-route">
        {task.nodeIds.map((id, i) => {
          const state = i < task.progress.visited ? 'visited' : task.status === T.EXECUTING && i === task.progress.visited ? 'next' : '';
          return (
            <span key={`${id}-${i}`} className="route-step">
              {i > 0 && <span className="route-arrow">→</span>}
              <span className={`route-node ${state}`}>{name(id)}</span>
            </span>
          );
        })}
      </div>
      <Stepper task={task} />
      <PhaseBody task={task} focused={focused} />
    </article>
  );
});

function useNow(ms: number) {
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const id = setInterval(() => setNow(Date.now()), ms);
    return () => clearInterval(id);
  }, [ms]);
  return now;
}

export function TasksPanel() {
  const composing = useUi(s => s.composerOpen);
  const setComposing = useUi(s => s.setComposerOpen);
  const tasks = useFleet(useShallow(s => Object.values(s.tasks)));
  const ready = useFleet(s => !!s.map);
  const now = useNow(1000);
  const visible = tasks
    .filter(t => !TERMINAL_TASK.has(t.status) || now - t.updatedAt < LINGER_MS)
    .sort((a, b) => b.createdAt - a.createdAt);
  const active = tasks.filter(t => !TERMINAL_TASK.has(t.status)).length;
  const done = tasks.filter(t => t.status === T.COMPLETED).length;

  const close = () => setComposing(false);

  return (
    <aside className="panel right" aria-label="Tasks">
      <div className="panel-head">
        <h2>Tasks</h2>
        <span className="muted">
          {active} active · {done} done
        </span>
        {!composing && (
          <button className="btn btn-primary btn-sm head-actions" disabled={!ready} onClick={() => setComposing(true)}>
            <Plus size={15} /> New task
          </button>
        )}
      </div>
      {composing && <Composer onClose={close} />}
      <div className="panel-scroll tasks">
        {visible.map(t => (
          <TaskCard key={t.id} task={t} />
        ))}
        {!visible.length && (
          <div className="empty">
            <strong>No active tasks</strong>
            <span>Create a patrol task to start a fleet auction.</span>
          </div>
        )}
      </div>
    </aside>
  );
}
