import { Activity, ChevronDown, Gavel, ChevronRight, Clock3, ListChecks, Plus, Trophy, XCircle } from 'lucide-react';
import { memo, useEffect, useRef, useState, type ReactNode } from 'react';
import { useShallow } from 'zustand/react/shallow';
import { TASK_STAGES, TERMINAL_TASK, TONE, TaskStatus as T, stageIndex, type Task, type Tone } from '../../core/models';
import { useFleet } from '../../state/fleetStore';
import { useAdapter, useAmrList, useNodeName } from '../../state/hooks';
import { AllocationBoard } from './AllocationBoard';
import { useUi } from '../../state/uiStore';
import { StatusPill } from '../common/StatusPill';
import { Composer } from './Composer';
import { deliveryStageText } from '../../core/delivery';

const LINGER_MS = 12_000;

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

/** Simulator: lowest cost wins. Live RMF: the dispatcher's QuickestFinishEvaluator — earliest finish wins. */
const bidValue = (task: Task, b: Task['bids'][number]) => (task.rmf ? b.eta : b.cost);
const fmtBid = (task: Task, v: number) => (task.rmf ? `${Math.round(v)} s` : v.toFixed(0));

function Bidding({ task }: { task: Task }) {
  const label = useFleetLabel();
  const meta = useAmrMeta();
  const submitted = task.bids.filter(b => b.state === 'submitted' && bidValue(task, b) != null);
  const vals = submitted.map(b => bidValue(task, b)!);
  const max = Math.max(1, ...vals);
  const best = vals.length ? Math.min(...vals) : null;
  return (
    <>
      <div className="phase-title" title={task.rmf ? 'Open-RMF dispatcher (QuickestFinishEvaluator): the fleet whose robot would finish this task first wins' : undefined}>
        Fleet bids{' '}
        <span className="muted">
          {submitted.length}/{task.bids.length} in · {task.rmf ? 'earliest finish wins' : 'lowest cost wins'}
        </span>
      </div>
      <div className="bids">
        {task.bids.map(b => {
          const m = meta(b.amrId);
          const v = b.state === 'submitted' ? bidValue(task, b) : null;
          const leading = v != null && v === best;
          return (
            <div key={b.fleet} className={`bid ${b.state}${leading ? ' leading' : ''}`} style={{ ['--amr' as string]: m.color }}>
              <span className="bid-fleet">{label(b.fleet)}</span>
              <span className="bid-robot">{b.amrId ? <><Dot color={m.color} />{m.name}</> : '…'}</span>
              <span className="bid-bar">
                <span className="bid-fill" style={{ width: v != null ? `${20 + 80 * (v / max)}%` : '0%' }} />
              </span>
              <span className="bid-val" title={task.rmf && b.cost != null ? `RMF cost ${b.cost.toFixed(1)}` : undefined}>
                {v != null ? fmtBid(task, v) : b.state === 'pending' ? 'bidding…' : 'no bid'}
              </span>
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
  const runner = task.bids
    .filter(b => b.state === 'submitted' && b.fleet !== task.winnerFleet && bidValue(task, b) != null)
    .sort((a, b) => bidValue(task, a)! - bidValue(task, b)!)[0];
  // delivery: the phase while it runs, and a failed load/unload also after the task ended
  const deliv = task.type === 'delivery' && (task.status === T.EXECUTING || task.rmf?.stage?.endsWith('failed'))
    ? deliveryStageText(task.rmf?.stage, task.rmf?.places ?? [], task.rmf?.times)
    : null;
  const tone: Tone = task.paused ? 'err' : task.rmf?.waiting ? 'warn' : deliv ? (deliv.tone as Tone) : TONE[task.status];
  // Live: progress is node by node along the route RMF planned; the simulator counts stops.
  const route = task.status === T.EXECUTING ? task.rmf?.route ?? null : null;
  const pct = route?.total ? (route.done / route.total) * 100 : (task.progress.visited / Math.max(1, task.progress.total)) * 100;
  return (
    <>
      <div className="winner" style={{ ['--amr' as string]: w.color }}>
        <Trophy size={15} className="winner-icon" />
        <span className="winner-text">
          <b>{w.name}</b> <span className="muted">· {label(task.winnerFleet)} fleet won</span>
        </span>
        {detailed && bid && bidValue(task, bid) != null && (
          <span className="winner-cost">{task.rmf ? 'finishes in' : 'cost'} {fmtBid(task, bidValue(task, bid)!)}</span>
        )}
      </div>
      {detailed && runner && (
        <div className="runner muted">
          Next best: {label(runner.fleet)} ({meta(runner.amrId).name}) · {task.rmf ? 'finishes in ' : ''}{fmtBid(task, bidValue(task, runner)!)}
        </div>
      )}
      <div className="progress-row">
        <span className="progress-label" data-tone={tone}>
          {task.paused
            ? 'Paused · robot E-STOP'
            : task.rmf?.waiting
              ? `Waiting for ${task.rmf.waiting.join(', ')}`
              : task.status === T.DISPATCHED && task.note
                ? task.note
                : deliv
                  ? deliv.text
                  : task.type === 'delivery' && task.status === T.EXECUTING
                    ? 'Delivering'
                    : WIN_TEXT[task.status] ?? task.status}
        </span>
        <span className="progress">
          <span className="progress-fill" style={{ width: `${pct}%` }} />
        </span>
        <span className="progress-text" title={route ? 'route nodes passed / total' : 'stops visited'}>
          {route ? `node ${route.done}/${route.total}` : `${task.progress.visited}/${task.progress.total}`}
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

const ORIGIN: Record<Task['origin'], string> = { operator: 'dashboard', demo: 'demo (wms_v2)', external: 'wms script', system: 'automatic' };
const categoryLabel = (t: Task) => {
  const c = t.rmf?.category ?? t.type;
  return c.charAt(0).toUpperCase() + c.slice(1);
};

const STAGE_TONE: Record<string, Tone> = {
  generated: 'idle', submitted: 'info', accepted: 'info', auction: 'warn', bid: 'warn', awarded: 'ok', dispatched: 'info',
  executing: 'info', completed: 'ok', rejected: 'err', failed: 'err', canceled: 'idle', cancel_requested: 'warn',
  resent: 'warn', lost: 'err',
};
const stageTone = (stage: string): Tone => STAGE_TONE[stage] ?? 'idle';

const secs = (ms: number) => (ms < 10_000 ? `${(ms / 1000).toFixed(1)} s` : ms < 120_000 ? `${Math.round(ms / 1000)} s` : `${Math.round(ms / 60_000)} min`);

/** Live RMF log of one task (collapsed by default): ids and every RMF event with its timing. */
function RmfDetail({ task }: { task: Task }) {
  const adapter = useAdapter();
  const [open, setOpen] = useState(false);
  const rmf = task.rmf!;
  const t0 = rmf.timeline[0]?.at ?? task.createdAt;
  const active = !TERMINAL_TASK.has(task.status);
  return (
    <div className="rmf-detail" onClick={e => e.stopPropagation()}>
      <div className="rmf-detail-bar">
        <button className="btn-link rmf-toggle" onClick={() => setOpen(!open)} aria-expanded={open}>
          {open ? <ChevronDown size={14} /> : <ChevronRight size={14} />} RMF log
          <span className="muted"> · {rmf.taskId ?? 'not accepted yet'} · {rmf.timeline.length} events</span>
        </button>
        {active && adapter.cancelTask && (
          <button className="btn btn-xs" onClick={() => adapter.cancelTask!(task.id)}>
            <XCircle size={13} /> Cancel
          </button>
        )}
      </div>
      {open && (
        <>
          <dl className="facts rmf-ids">
            <dt>Request</dt>
            <dd title="ApiRequest.request_id on /task_api_requests">{rmf.requestId ?? '—'}</dd>
            <dt>Places</dt>
            <dd>{rmf.places.length ? rmf.places.join(' → ') : '—'}</dd>
            {rmf.estimateMs != null && active && (
              <>
                <dt>RMF estimate</dt>
                <dd>{secs(rmf.estimateMs)} left</dd>
              </>
            )}
          </dl>
          <ol className="timeline">
            {rmf.timeline.map((e, i) => (
              <li key={i} data-tone={stageTone(e.stage)}>
                <span className="tl-dot" />
                <span className="tl-time">+{secs(e.at - t0)}</span>
                <span className="tl-text">{e.text}</span>
              </li>
            ))}
          </ol>
        </>
      )}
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
        <span className="task-kind">
          {categoryLabel(task)} · {task.rmf ? ORIGIN[task.origin] : task.origin === 'demo' ? 'demo' : 'operator'}
        </span>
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
      {task.rmf && focused && <RmfDetail task={task} />}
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

/** KPI tiles that filter the task list when clicked. */
type KpiFilter = 'flow' | 'done' | 'failed' | null;
const KPI_FILTERS: Record<Exclude<KpiFilter, null>, { label: string; test: (t: Task) => boolean }> = {
  flow: { label: 'In flow', test: t => !TERMINAL_TASK.has(t.status) },
  done: { label: 'Completed', test: t => t.status === T.COMPLETED },
  failed: { label: 'Failed / cancelled', test: t => t.status === T.FAILED || t.status === T.CANCELLED },
};

/** Live RMF KPIs over the tasks the dashboard knows about. Generated / In flow / Completed / Failed tiles
 *  are buttons: clicking one shows only those tasks in the list (click again to show all). */
function Kpis({ tasks, filter, onFilter }: { tasks: Task[]; filter: KpiFilter; onFilter: (f: KpiFilter) => void }) {
  const live = tasks.filter(t => t.rmf && t.origin !== 'system');
  if (!live.length) return null;
  const done = live.filter(t => t.status === T.COMPLETED);
  const failed = live.filter(t => t.status === T.FAILED || t.status === T.CANCELLED);
  const avg = (xs: number[]) => (xs.length ? xs.reduce((a, b) => a + b, 0) / xs.length : null);
  const alloc = avg(live.map(t => (t.rmf!.times.awarded ?? 0) - (t.rmf!.times.generated ?? t.createdAt)).filter(x => x > 0));
  // both timestamps needed: a task first seen already executing has no 'executing' time (completed - 0 = decades)
  const exec = avg(done.filter(t => t.rmf!.times.completed && t.rmf!.times.executing).map(t => t.rmf!.times.completed! - t.rmf!.times.executing!).filter(x => x > 0));
  const items: [string, string, Tone | undefined, KpiFilter | 'all' | undefined][] = [
    ['Generated', String(live.length), undefined, 'all'],
    ['In flow', String(live.length - done.length - failed.length), undefined, 'flow'],
    ['Completed', String(done.length), done.length ? 'ok' : undefined, 'done'],
    ['Failed / cancelled', String(failed.length), failed.length ? 'err' : undefined, 'failed'],
    ['Avg allocation', alloc != null ? secs(alloc) : '—', undefined, undefined],
    ['Avg execution', exec != null ? secs(exec) : '—', undefined, undefined],
  ];
  return (
    <div className="kpis">
      {items.map(([k, v, tone, f]) =>
        f ? (
          <button
            key={k}
            className="kpi kpi-btn"
            data-tone={tone}
            aria-pressed={f === 'all' ? filter === null : filter === f}
            title={f === 'all' ? 'Show all tasks' : `Show only: ${k.toLowerCase()} (click again for all)`}
            onClick={() => onFilter(f === 'all' || filter === f ? null : f)}
          >
            <span className="kpi-v">{v}</span>
            <span className="kpi-k">{k}</span>
          </button>
        ) : (
          <div key={k} className="kpi" data-tone={tone}>
            <span className="kpi-v">{v}</span>
            <span className="kpi-k">{k}</span>
          </div>
        ),
      )}
    </div>
  );
}

/** Every RMF event of every task, newest first. */
function ActivityFeed({ tasks }: { tasks: Task[] }) {
  const setFocused = useUi(s => s.setFocusedTask);
  const setView = useUi(s => s.setTasksView);
  const events = tasks
    .flatMap(t => (t.rmf?.timeline ?? []).map(e => ({ ...e, task: t })))
    .sort((a, b) => b.at - a.at)
    .slice(0, 300);
  if (!events.length)
    return (
      <div className="empty">
        <strong>No RMF activity yet</strong>
        <span>Every request, auction, bid, award and robot update shows up here.</span>
      </div>
    );
  return (
    <ol className="timeline feed">
      {events.map((e, i) => (
        <li key={i} data-tone={stageTone(e.stage)}>
          <span className="tl-dot" />
          <span className="tl-time">{new Date(e.at).toLocaleTimeString([], { hour12: false })}</span>
          <button
            className="btn-link tl-task"
            onClick={() => {
              setFocused(e.task.id);
              setView('tasks');
            }}
          >
            {e.task.label}
          </button>
          <span className="tl-text">{e.text}</span>
        </li>
      ))}
    </ol>
  );
}

export function TasksPanel() {
  const composing = useUi(s => s.composerOpen);
  const setComposing = useUi(s => s.setComposerOpen);
  const view = useUi(s => s.tasksView);
  const setView = useUi(s => s.setTasksView);
  const tasks = useFleet(useShallow(s => Object.values(s.tasks)));
  const amrs = useAmrList();
  const ready = useFleet(s => !!s.map);
  const now = useNow(1000);
  const [showDone, setShowDone] = useState(false);
  const [kpiFilter, setKpiFilter] = useState<KpiFilter>(null);
  const finished = tasks.filter(t => TERMINAL_TASK.has(t.status) && t.origin !== 'system');
  const visible = (
    kpiFilter
      ? // a KPI filter shows ALL tasks of that kind (finished ones too), robots' own tasks excluded like the tiles
        tasks.filter(t => t.rmf && t.origin !== 'system' && KPI_FILTERS[kpiFilter].test(t))
      : tasks.filter(t => !TERMINAL_TASK.has(t.status) || now - t.updatedAt < LINGER_MS || (showDone && t.origin !== 'system'))
  ).sort((a, b) => b.createdAt - a.createdAt);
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
      <div className="tasks-bar">
        <div className="seg seg-3" role="tablist" aria-label="View">
          <button className="seg-btn" role="tab" aria-selected={view === 'tasks'} onClick={() => setView('tasks')}>
            <ListChecks size={14} /> Tasks
          </button>
          <button className="seg-btn" role="tab" aria-selected={view === 'allocation'} onClick={() => setView('allocation')}>
            <Gavel size={14} /> Allocation
          </button>
          <button className="seg-btn" role="tab" aria-selected={view === 'activity'} onClick={() => setView('activity')}>
            <Activity size={14} /> Activity
          </button>
        </div>
        {view === 'tasks' && finished.length > 0 && (
          <label className="switch" title="Keep completed, failed and cancelled tasks in the list">
            <input type="checkbox" checked={showDone} onChange={e => setShowDone(e.target.checked)} />
            <span className="switch-track" aria-hidden="true" />
            <Clock3 size={13} /> Finished ({finished.length})
          </label>
        )}
      </div>
      <Kpis tasks={tasks} filter={kpiFilter} onFilter={f => { setKpiFilter(f); if (f) setView('tasks'); }} />
      {kpiFilter && view === 'tasks' && (
        <div className="kpi-filter-bar">
          Showing <strong>{KPI_FILTERS[kpiFilter].label.toLowerCase()}</strong> tasks ({visible.length})
          <button className="btn-link" onClick={() => setKpiFilter(null)}>
            Show all
          </button>
        </div>
      )}
      <div className="panel-scroll tasks">
        {view === 'activity' ? (
          <ActivityFeed tasks={tasks} />
        ) : view === 'allocation' ? (
          <AllocationBoard tasks={tasks} amrs={amrs} />
        ) : (
          <>
            {visible.map(t => (
              <TaskCard key={t.id} task={t} />
            ))}
            {!visible.length && (
              <div className="empty">
                <strong>{kpiFilter ? `No ${KPI_FILTERS[kpiFilter].label.toLowerCase()} tasks` : 'No active tasks'}</strong>
                <span>{kpiFilter ? 'Click the tile again to show all tasks.' : 'Create a task to start an RMF fleet auction.'}</span>
              </div>
            )}
          </>
        )}
      </div>
    </aside>
  );
}
