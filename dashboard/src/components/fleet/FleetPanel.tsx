import { ChevronDown, OctagonX, Zap } from 'lucide-react';
import { memo, useState } from 'react';
import { TONE, effectiveStatus, nextStopNode, type Amr, type TopicSample } from '../../core/models';
import { useFleet } from '../../state/fleetStore';
import { useAdapter, useAmr, useNodeName } from '../../state/hooks';
import { useUi } from '../../state/uiStore';
import { useConfirm } from '../common/Confirm';
import { StatusPill } from '../common/StatusPill';

function BatteryGauge({ soc, charging }: { soc: number; charging: boolean }) {
  const level = soc < 30 ? 'err' : soc < 50 ? 'warn' : 'ok';
  return (
    <div className={`batt${charging ? ' charging' : ''}`} title={`Battery ${soc.toFixed(1)}%${charging ? ' · charging' : ''}`}>
      <span className="batt-bar">
        <span className="batt-fill" data-level={level} style={{ width: `${Math.max(0, Math.min(100, soc))}%` }} />
      </span>
      <span className="batt-pct" data-level={level}>
        {charging && <Zap size={12} className="batt-bolt" />}
        {Math.round(soc)}%
      </span>
    </div>
  );
}

function Details({ amr, topics }: { amr: Amr; topics: TopicSample[] }) {
  return (
    <div className="details anim-rise">
      <dl className="facts">
        <dt>Model</dt>
        <dd>{amr.model}</dd>
        <dt>Speed</dt>
        <dd>{Math.abs(amr.velocity.v).toFixed(2)} m/s</dd>
        <dt>Battery</dt>
        <dd>{amr.battery.voltage.toFixed(2)} V</dd>
        <dt>Position</dt>
        <dd>
          {amr.pose.x.toFixed(2)}, {(-amr.pose.y).toFixed(2)} m
        </dd>
      </dl>
      <div className="topics-title">ROS topics</div>
      {topics.map(t => (
        <div key={t.name} className={`t-row${t.hz ? '' : ' stale'}`} title={t.type}>
          <span className="t-dot" />
          <span className="t-name">{t.name}</span>
          <span className="t-hz">{t.hz ? `${t.hz.toFixed(1)} Hz` : 'idle'}</span>
          <span className="t-val">{t.value}</span>
        </div>
      ))}
    </div>
  );
}

function useTaskLine(amr: Amr) {
  const task = useFleet(s => (amr.taskId ? s.tasks[amr.taskId] : undefined));
  const name = useNodeName();
  if (amr.estop.self || amr.estop.fleet) {
    const why = amr.estop.self ? 'E-STOP engaged' : 'Held by global E-STOP';
    return task ? `${why} · ${task.label} paused` : `${why}`;
  }
  if (task) {
    const next = nextStopNode(amr);
    return `${task.label} · ${task.progress.visited}/${task.progress.total} stops${next ? ` · next ${name(next)}` : ''}`;
  }
  return amr.detail || '—';
}

const RobotCard = memo(function RobotCard({ id }: { id: string }) {
  const amr = useAmr(id)!;
  const selected = useUi(s => s.selected.includes(id));
  const toggle = useUi(s => s.toggleSelected);
  const [open, setOpen] = useState(false);
  const adapter = useAdapter();
  const confirm = useConfirm();
  const taskLine = useTaskLine(amr);
  const status = effectiveStatus(amr);

  const onEstop = async () => {
    if (amr.estop.self) {
      const ok = await confirm({
        title: `Release E-STOP on ${amr.name}?`,
        confirmLabel: 'Release',
        body: amr.estop.fleet
          ? 'The robot E-STOP is cleared, but the global E-STOP is still active and keeps it stopped.'
          : `${amr.name} resumes its current activity.`,
      });
      if (ok) await adapter.releaseEstop(id);
      return;
    }
    const ok = await confirm({
      title: 'Emergency stop',
      danger: true,
      confirmLabel: `Stop ${amr.name}`,
      body: (
        <>
          <p className="modal-lead">Stop {amr.name}?</p>
          <p>Only this robot is affected. It halts immediately and holds position until released.</p>
        </>
      ),
    });
    if (ok) await adapter.estop(id);
  };

  return (
    <article
      className={`robot${selected ? ' selected' : ''}${status === 'ESTOP' ? ' is-estop' : ''}`}
      data-tone={TONE[status]}
      style={{ ['--amr' as string]: amr.color }}
      onClick={e => {
        if (!(e.target as HTMLElement).closest('button, input, .details')) toggle(id);
      }}
    >
      <div className="robot-top">
        <input type="checkbox" className="chk" checked={selected} onChange={() => toggle(id)} aria-label={`Highlight ${amr.name} on the map`} />
        <span className="robot-dot" />
        <span className="robot-name">{amr.name}</span>
        <StatusPill status={status} />
      </div>
      <div className="robot-task" title={taskLine}>
        {taskLine}
      </div>
      <div className="robot-bottom">
        <BatteryGauge soc={amr.battery.soc} charging={amr.battery.charging} />
        <button
          className={`btn-estop${amr.estop.self ? ' is-release' : ''}`}
          onClick={onEstop}
          title={amr.estop.self ? `Release E-STOP on ${amr.name}` : `Emergency stop ${amr.name} only`}
        >
          <OctagonX size={13} />
          {amr.estop.self ? 'Release' : 'E-STOP'}
        </button>
        <button className="icon-btn more" aria-expanded={open} aria-label={`${open ? 'Hide' : 'Show'} details for ${amr.name}`} onClick={() => setOpen(o => !o)}>
          <ChevronDown size={16} />
        </button>
      </div>
      {open && <Details amr={amr} topics={amr.topics} />}
    </article>
  );
});

export function FleetPanel() {
  const fleets = useFleet(s => s.fleet.fleets);
  const ids = useFleet(s => s.amrIds);
  const { setSelected } = useUi.getState();
  const anySelected = useUi(s => s.selected.length > 0);
  return (
    <aside className="panel left" aria-label="Robots">
      <div className="panel-head">
        <h2>Robots</h2>
        <span className="muted">{ids.length}</span>
        <div className="head-actions">
          {anySelected ? (
            <button className="btn btn-link" onClick={() => setSelected([])}>
              Clear highlight
            </button>
          ) : (
            <button className="btn btn-link" onClick={() => setSelected([...ids])}>
              Highlight all
            </button>
          )}
        </div>
      </div>
      <div className="panel-scroll">
        {fleets.map(f => {
          const members = f.robots.filter(r => ids.includes(r));
          if (!members.length) return null;
          return (
            <section key={f.name} className="fleet-group">
              <div className="fleet-title">
                <span>{f.label}</span>
                <span className="muted">{f.name}</span>
              </div>
              {members.map(id => (
                <RobotCard key={id} id={id} />
              ))}
            </section>
          );
        })}
      </div>
    </aside>
  );
}
