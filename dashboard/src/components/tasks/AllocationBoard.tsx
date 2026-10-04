import { Check, Gavel, Hourglass, ListOrdered, Loader2, Minus, Trophy } from 'lucide-react';
import { TaskStatus as T, TERMINAL_TASK, type Amr, type Bid, type Task } from '../../core/models';
import { useNodeName } from '../../state/hooks';

// One view of the whole allocation flow: which task is up for auction, how every active robot takes part in
// it, who wins — and then what each robot is executing and has queued.

const IN_AUCTION = new Set<Task['status']>([T.BIDDING, T.AWARDED]);
const WAITING = new Set<Task['status']>([T.CREATED, T.ALLOCATING, T.QUEUED]);

/** Simulator bids are costs (lowest wins); live RMF bids are finish times (QuickestFinishEvaluator). */
const bidValue = (task: Task, b: Bid) => (task.rmf ? b.eta : b.cost);
const fmtBid = (task: Task, v: number) => (task.rmf ? `finishes in ${Math.round(v)} s` : `cost ${v.toFixed(0)}`);

type RowState = { kind: 'out' | 'wait' | 'bidding' | 'bid' | 'sibling' | 'nobid' | 'won' | 'lost'; text: string; value?: number };

function rowState(task: Task, amr: Amr): RowState {
  const p = task.participants.find(x => x.fleet === amr.fleet);
  if (task.participants.length && !p?.eligible) return { kind: 'out', text: p?.reason || 'fleet cannot bid' };
  if (task.status === T.CREATED || task.status === T.ALLOCATING || task.status === T.QUEUED) return { kind: 'wait', text: 'waiting for the auction' };
  // decided once awarded (or later, when the winner is known)
  const decided = task.status === T.AWARDED || (task.winnerFleet != null && !IN_AUCTION.has(task.status));
  if (decided) return task.winnerId === amr.id ? { kind: 'won', text: 'WON' } : { kind: 'lost', text: 'not won' };
  const b = task.bids.find(x => x.fleet === amr.fleet);
  if (!b || b.state === 'pending') return { kind: 'bidding', text: 'bidding…' };
  if (b.state === 'withdrawn') return { kind: 'nobid', text: 'no bid' };
  if (b.amrId && b.amrId !== amr.id) return { kind: 'sibling', text: `fleet bid with ${b.amrId}` };
  const v = bidValue(task, b);
  return { kind: 'bid', text: v != null ? fmtBid(task, v) : 'bid in', value: v ?? undefined };
}

function AuctionCard({ task, amrs, upcoming }: { task: Task | null; amrs: Amr[]; upcoming: Task[] }) {
  const name = useNodeName();
  if (!task)
    return (
      <section className="ab-card">
        <div className="ab-title">
          <Gavel size={15} /> Auction
        </div>
        <p className="hint">No task is being auctioned. Send tasks from “New task” — each one is auctioned here, one after another.</p>
        {upcoming.length > 0 && <Upcoming tasks={upcoming} />}
      </section>
    );
  const states = amrs.map(a => ({ a, s: rowState(task, a) }));
  const vals = states.map(x => x.s.value).filter((v): v is number => v != null);
  const max = Math.max(1, ...vals);
  const best = vals.length ? Math.min(...vals) : null;
  const decided = states.some(x => x.s.kind === 'won');
  return (
    <section className="ab-card" key={task.id}>
      <div className="ab-title">
        <Gavel size={15} /> Auction
        <span className={`ab-phase${decided ? ' done' : ''}`}>{decided ? 'allocated' : task.status === T.BIDDING ? 'bidding' : 'opening'}</span>
      </div>
      <div className="ab-task anim-rise">
        <span className="ab-task-id">{task.label}</span>
        <span className="ab-task-place">{task.nodeIds.map(name).join(' → ') || '—'}</span>
        <span className="muted">{task.rmf ? 'earliest finish wins' : 'lowest cost wins'}</span>
      </div>
      <ul className="ab-rows">
        {states.map(({ a, s }, i) => (
          <li key={a.id} className={`ab-row ${s.kind}${s.value != null && s.value === best && !decided ? ' leading' : ''}`} style={{ ['--amr' as string]: a.color, animationDelay: `${i * 80}ms` }}>
            <span className="robot-dot" />
            <span className="ab-name">{a.name}</span>
            <span className="ab-bar">{s.value != null && <span className="ab-fill" style={{ width: `${25 + 75 * (s.value / max)}%` }} />}</span>
            <span className="ab-state">
              {s.kind === 'bidding' && <Loader2 size={12} className="spin" />}
              {s.kind === 'won' && <Trophy size={12} />}
              {s.kind === 'lost' && <Minus size={12} />}
              {s.text}
            </span>
          </li>
        ))}
        {!amrs.length && <li className="hint">No robot is online.</li>}
      </ul>
      {upcoming.length > 0 && <Upcoming tasks={upcoming} />}
    </section>
  );
}

function Upcoming({ tasks }: { tasks: Task[] }) {
  const name = useNodeName();
  return (
    <div className="ab-next">
      <Hourglass size={13} /> Next for auction:
      {tasks.slice(0, 6).map(t => (
        <span key={t.id} className="ab-chip" title={t.nodeIds.map(name).join(' → ')}>
          {t.label}
        </span>
      ))}
      {tasks.length > 6 && <span className="muted">+{tasks.length - 6}</span>}
    </div>
  );
}

function ExecutionCard({ amrs, tasks }: { amrs: Amr[]; tasks: Task[] }) {
  const name = useNodeName();
  return (
    <section className="ab-card">
      <div className="ab-title">
        <ListOrdered size={15} /> Execution
      </div>
      <ul className="ab-exec">
        {amrs.map(a => {
          const current = a.taskId ? tasks.find(t => t.id === a.taskId && t.status === T.EXECUTING) : undefined;
          const queued = tasks.filter(t => t.winnerId === a.id && (t.status === T.DISPATCHED || t.status === T.AWARDED) && t.id !== current?.id);
          const done = tasks.filter(t => t.winnerId === a.id && t.status === T.COMPLETED).length;
          const route = current?.rmf?.route;
          const pct = current ? (route?.total ? (route.done / route.total) * 100 : (current.progress.visited / Math.max(1, current.progress.total)) * 100) : 0;
          return (
            <li key={a.id} className={`ab-exec-row${current ? ' busy' : ''}`} style={{ ['--amr' as string]: a.color }}>
              <div className="ab-exec-top">
                <span className="robot-dot" />
                <span className="ab-name">{a.name}</span>
                <span className="ab-counts">
                  <span title="tasks queued on this robot">{queued.length} queued</span> · <span title="tasks completed">{done} done</span>
                </span>
              </div>
              {current ? (
                <>
                  <div className="ab-exec-task">
                    <b>{current.label}</b> → {current.nodeIds.map(name).join(' → ')}
                    {current.rmf?.waiting && <span className="ab-wait"> · waiting for {current.rmf.waiting.join(', ')}</span>}
                  </div>
                  <div className="progress-row">
                    <span className="progress">
                      <span className="progress-fill" style={{ width: `${pct}%` }} />
                    </span>
                    <span className="progress-text">{route?.total ? `node ${route.done}/${route.total}` : `${current.progress.visited}/${current.progress.total}`}</span>
                  </div>
                </>
              ) : (
                <div className="ab-exec-task muted">{a.status === 'RETURNING' ? 'Returning to its dock' : a.status === 'CHARGING' ? 'Docked · charging' : 'Idle'}</div>
              )}
              {queued.length > 0 && (
                <div className="ab-queue">
                  Queue:{' '}
                  {queued.map(t => (
                    <span key={t.id} className="ab-chip">
                      {t.label} {t.nodeIds.map(name).join('→')}
                    </span>
                  ))}
                </div>
              )}
            </li>
          );
        })}
      </ul>
    </section>
  );
}

export function AllocationBoard({ tasks, amrs }: { tasks: Task[]; amrs: Amr[] }) {
  const active = amrs.filter(a => (a.live ? a.live.online && a.status !== 'STARTING' : true));
  const open = tasks.filter(t => !TERMINAL_TASK.has(t.status) && t.origin !== 'system').sort((a, b) => a.createdAt - b.createdAt);
  // RMF auctions one task at a time: the one in bidding / just awarded is "the" auction; waiting ones queue up.
  const current = open.find(t => IN_AUCTION.has(t.status)) ?? open.find(t => t.status === T.ALLOCATING) ?? null;
  const upcoming = open.filter(t => WAITING.has(t.status) && t.id !== current?.id);
  const executing = open.filter(t => t.status === T.EXECUTING).length;
  const onRobots = open.filter(t => t.status === T.DISPATCHED || t.status === T.AWARDED).length;
  return (
    <div className="ab">
      <div className="ab-summary">
        <span>
          <b>{upcoming.length}</b> waiting
        </span>
        <span>
          <b>{current ? 1 : 0}</b> in auction
        </span>
        <span>
          <b>{onRobots}</b> queued on robots
        </span>
        <span>
          <b>{executing}</b> executing
        </span>
        <span>
          <Check size={12} /> <b>{tasks.filter(t => t.status === T.COMPLETED).length}</b> done
        </span>
      </div>
      <AuctionCard task={current} amrs={active} upcoming={upcoming} />
      <ExecutionCard amrs={active} tasks={tasks} />
    </div>
  );
}
