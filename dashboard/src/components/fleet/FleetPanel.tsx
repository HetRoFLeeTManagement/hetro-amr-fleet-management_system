import { ChevronDown, Gauge, LocateFixed, MapPin, Navigation, OctagonX, PackageOpen, Route, XCircle, Zap } from 'lucide-react';
import { memo, useEffect, useState } from 'react';
import { TONE, effectiveStatus, nextStopNode, type Amr, type TopicSample } from '../../core/models';
import { useFleet } from '../../state/fleetStore';
import { useAdapter, useAmr, useNodeName } from '../../state/hooks';
import { useUi } from '../../state/uiStore';
import { useConfirm } from '../common/Confirm';
import { StatusPill } from '../common/StatusPill';
import { useSystem } from '../../state/systemStore';
import { JACK_ROBOTS, JackControl, jackLabel } from '../dev/JackControl';
/** After an E-STOP the button (now Release) ignores clicks this long. */
const RELEASE_GUARD_MS = 3000;
/** robot -> when this page first saw its E-STOP. Module level: the robot card re-mounts on live updates, so a ref
 *  inside it was reset every time and the guard never ran out. */
const estopSince = new Map<string, number>();

function BatteryGauge({ soc, charging, known = true }: { soc: number; charging: boolean; known?: boolean }) {
  if (!known)
    return (
      <div className="batt unknown" title="No battery reading (robot stack off)">
        <span className="batt-bar" />
        <span className="batt-pct">—</span>
      </div>
    );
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
        <dd>{amr.live && !amr.live.batteryKnown ? '—' : `${amr.battery.voltage.toFixed(2)} V`}</dd>
        <dt>Position</dt>
        <dd>
          {amr.pose.x.toFixed(2)}, {(-amr.pose.y).toFixed(2)} m · {Math.round((-amr.pose.yaw * 180) / Math.PI)}°
          {amr.live && (amr.live.poseSource === 'dock' || amr.live.poseSource === 'last') && <span className="muted"> ({amr.live.poseSource === 'dock' ? 'dock' : 'last known'})</span>}
        </dd>
        {amr.live && (
          <>
            <dt>Turn rate</dt>
            <dd>{amr.velocity.w.toFixed(2)} rad/s</dd>
          </>
        )}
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

/** Live view: where the robot is on the RMF nav graph (node / lane), its route progress and speed. */
function LiveStrip({ amr }: { amr: Amr }) {
  const name = useNodeName();
  const g = amr.live?.graph;
  const path = amr.path;
  const nodes = path ? path.points.filter(p => p.nodeId) : [];
  const done = path ? path.points.slice(0, path.next).filter(p => p.nodeId).length : 0;
  const where = !g ? null : g.at ? `At ${name(g.at)}` : g.from && g.to ? `${name(g.from)} → ${name(g.to)}` : g.from ? `Near ${name(g.from)}` : 'Off the graph';
  return (
    <div className="live-strip">
      {where && (
        <span className="live-chip" data-tone={g?.at ? 'ok' : 'info'} title="Position on the RMF nav graph">
          <MapPin size={12} /> {where}
        </span>
      )}
      {path && nodes.length > 0 && (
        <span className="live-chip" data-tone="info" title="Nodes of the RMF route passed / total">
          <Route size={12} /> node {Math.min(done, nodes.length)}/{nodes.length}
        </span>
      )}
      <span className="live-chip" data-tone={Math.abs(amr.velocity.v) > 0.02 ? 'info' : 'idle'} title="Speed from /odom">
        <Gauge size={12} /> {Math.abs(amr.velocity.v).toFixed(2)} m/s
      </span>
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

/**
 * RViz-style manual control under each robot: pose estimate (when localization is lost), a direct Nav2 goal,
 * and cancelling Nav2 goals. Both poses are drawn on the map: press = position, drag = heading.
 */
function ManualControls({ amr }: { amr: Amr }) {
  const adapter = useAdapter();
  const confirm = useConfirm();
  const manual = useUi(s => s.manual);
  const startManual = useUi(s => s.startManual);
  if (!adapter.sendNavGoal || !adapter.setInitialPose) return null;
  const usable = !amr.live || amr.live.online;
  const active = manual?.robot === amr.id ? manual.tool : null;
  const goal = async () => {
    if (amr.taskId) {
      const ok = await confirm({
        title: `Manual goal for ${amr.name}?`,
        confirmLabel: 'Draw goal',
        danger: true,
        body: (
          <>
            <p className="modal-lead">{amr.name} is working on an RMF task.</p>
            <p>A manual Nav2 goal replaces RMF's current command; RMF may send its own goal again. Cancel the task first for a clean manual test.</p>
          </>
        ),
      });
      if (!ok) return;
    }
    startManual(amr.id, 'goal');
  };
  return (
    <div className="manual-row" onClick={e => e.stopPropagation()}>
      <button
        className={`btn btn-xs${active === 'pose' ? ' btn-primary' : ''}`}
        disabled={!usable}
        onClick={() => startManual(amr.id, 'pose')}
        title="2D Pose Estimate: re-localize the robot (publishes /<robot>/initialpose). Draw it on the map."
      >
        <LocateFixed size={13} /> Set pose
      </button>
      <button
        className={`btn btn-xs${active === 'goal' ? ' btn-primary' : ''}`}
        disabled={!usable}
        onClick={goal}
        title="2D Goal Pose: send a Nav2 goal directly, bypassing RMF (publishes /<robot>/goal_pose). Draw it on the map."
      >
        <Navigation size={13} /> Nav goal
      </button>
      {adapter.cancelNavGoal && (
        <button className="btn btn-xs" disabled={!usable} onClick={() => adapter.cancelNavGoal!(amr.id)} title="Cancel all Nav2 goals of this robot">
          <XCircle size={13} /> Cancel goal
        </button>
      )}
    </div>
  );
}

/** Payload jack row (robots whose telemetry carries `jack`, i.e. limo2): live state + re-zero / mark / full moves. */
function JackRow({ id }: { id: string }) {
  const info = useSystem(s => s.telemetry?.robots[id]?.jack ?? null);
  const [open, setOpen] = useState(false);
  const { label, tone } = jackLabel(info?.state, info?.stale);
  return (
    <div className="robot-jack">
      <button className="robot-jack-head" aria-expanded={open} onClick={() => setOpen(o => !o)} title="Payload jack: lower to 0, raise, re-zero">
        <PackageOpen size={13} />
        <span>Jack</span>
        <strong data-tone={tone}>{label}</strong>
        <ChevronDown size={14} className="robot-jack-chev" />
      </button>
      {open && <JackControl robot={id} compact />}
    </div>
  );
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
  // limo2's jack row is always shown (also before the jack server reports in), so re-zero is always findable
  const hasJack = JACK_ROBOTS.includes(id) && !!amr.live;

  // 2026-11-28: E-STOP acts on the first click (no dialog - stopping is always the safe direction). The same button
  // then becomes Release, so for RELEASE_GUARD_MS it ignores clicks (a double click or a layout shift under the
  // pointer used to release the robot by accident), and the release dialog is a danger dialog: the keyboard focus
  // starts on "Keep stopped".
  useEffect(() => {
    if (!amr.estop.self) estopSince.delete(id);
    else if (!estopSince.has(id)) estopSince.set(id, Date.now());
  }, [amr.estop.self, id]);
  const onEstop = async () => {
    if (amr.estop.self) {
      if (Date.now() - (estopSince.get(id) ?? 0) < RELEASE_GUARD_MS) return;
      const ok = await confirm({
        title: `Release E-STOP on ${amr.name}?`,
        danger: true,
        confirmLabel: `Release ${amr.name}`,
        cancelLabel: 'Keep stopped',
        body: amr.estop.fleet ? (
          'The robot E-STOP is cleared, but the global E-STOP is still active and keeps it stopped.'
        ) : (
          <>
            <p className="modal-lead">{amr.name} may start moving right away.</p>
            <p>
              RMF control comes back: a task that was paused by this E-STOP continues (a cancelled one does not), and an
              idle robot may drive back to its dock. Make sure its path is clear.
            </p>
          </>
        ),
      });
      if (ok) await adapter.releaseEstop(id);
      return;
    }
    estopSince.set(id, Date.now());
    await adapter.estop(id);
  };

  return (
    <article
      className={`robot${selected ? ' selected' : ''}${status === 'ESTOP' ? ' is-estop' : ''}${amr.live && !amr.live.online ? ' is-offline' : ''}`}
      data-tone={TONE[status]}
      style={{ ['--amr' as string]: amr.color }}
      onClick={e => {
        if (!(e.target as HTMLElement).closest('button, input, .details, .robot-jack')) toggle(id);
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
      {amr.live?.online && <LiveStrip amr={amr} />}
      <div className="robot-bottom">
        <BatteryGauge soc={amr.battery.soc} charging={amr.battery.charging} known={!amr.live || amr.live.batteryKnown} />
        {adapter.capabilities.estop !== false && (
        <button
          className={`btn-estop${amr.estop.self ? ' is-release' : ''}`}
          disabled={!!amr.live && !amr.live.online && !amr.estop.self}
          onClick={onEstop}
          title={amr.estop.self ? `Release E-STOP on ${amr.name}` : `Emergency stop ${amr.name} only`}
        >
          <OctagonX size={13} />
          {amr.estop.self ? 'Release' : 'E-STOP'}
        </button>
        )}
        <button className="icon-btn more" aria-expanded={open} aria-label={`${open ? 'Hide' : 'Show'} details for ${amr.name}`} onClick={() => setOpen(o => !o)}>
          <ChevronDown size={16} />
        </button>
      </div>
      <ManualControls amr={amr} />
      {hasJack && <JackRow id={id} />}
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
