import { useEffect, useState } from 'react';
import { AmrStatus, TaskStatus, effectiveStatus, isStopped, type Tone } from '../core/models';
import { useFleet } from '../state/fleetStore';
import { useActiveTasks, useAdapter, useAmrList } from '../state/hooks';
import { GlobalActions } from './controls/GlobalControls';
import { useUi } from '../state/uiStore';
import { Loader2, Play, Power } from 'lucide-react';
import { useSystem } from '../state/systemStore';
import { isDemo, setDemo } from '../adapters';
import { ModeSwitch } from './system/CommMode';
import { SiteSwitch } from './system/SiteSwitch';

function Clock() {
  const [now, setNow] = useState(() => new Date());
  useEffect(() => {
    const id = setInterval(() => setNow(new Date()), 1000);
    return () => clearInterval(id);
  }, []);
  return <time className="clock">{now.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false })}</time>;
}

/** The fleet status chip. Click: what exactly needs attention (and what is merely offline). */
function StatusChip({ sys, reasons, notes }: { sys: { tone: Tone; text: string; detail: string }; reasons: { tone: Tone; text: string }[]; notes: string[] }) {
  const [open, setOpen] = useState(false);
  useEffect(() => {
    if (!open) return;
    const close = (e: MouseEvent | KeyboardEvent) => {
      if (e instanceof KeyboardEvent ? e.key === 'Escape' : !(e.target as HTMLElement).closest('.sys-wrap')) setOpen(false);
    };
    document.addEventListener('mousedown', close);
    document.addEventListener('keydown', close);
    return () => {
      document.removeEventListener('mousedown', close);
      document.removeEventListener('keydown', close);
    };
  }, [open]);
  return (
    <div className="sys-wrap">
      <button className="sys-chip" data-tone={sys.tone} title={`${sys.detail} - click for details`} aria-expanded={open} onClick={() => setOpen(!open)}>
        <span className="dot" />
        {sys.text}
      </button>
      {open && (
        <div className="sys-pop" role="dialog" aria-label="Fleet status details">
          <div className="sys-pop-title">{sys.text}</div>
          {reasons.length ? (
            <ul className="sys-pop-list">
              {reasons.map((r, i) => (
                <li key={i} data-tone={r.tone}>
                  <span className="dot" />
                  {r.text}
                </li>
              ))}
            </ul>
          ) : (
            <p className="sys-pop-ok">Nothing needs attention.</p>
          )}
          {notes.length > 0 && (
            <>
              <div className="sys-pop-sub">Not counted</div>
              <ul className="sys-pop-list">
                {notes.map(n => (
                  <li key={n} data-tone="idle">
                    <span className="dot" />
                    {n}
                  </li>
                ))}
              </ul>
            </>
          )}
        </div>
      )}
    </div>
  );
}

function Stat({ label, value, tone }: { label: string; value: string; tone?: Tone }) {
  return (
    <div className="stat" data-tone={tone}>
      <span className="stat-value">{value}</span>
      <span className="stat-label">{label}</span>
    </div>
  );
}

export function Header() {
  const adapter = useAdapter();
  const map = useFleet(s => s.map);
  const fleet = useFleet(s => s.fleet);
  const amrs = useAmrList();
  const active = useActiveTasks();

  const statuses = amrs.map(effectiveStatus);
  const working = statuses.filter(s => s === AmrStatus.EXECUTING || s === AmrStatus.DISPATCHED || s === AmrStatus.MOVING).length;
  const auctions = active.filter(t => t.status === TaskStatus.ALLOCATING || t.status === TaskStatus.BIDDING).length;
  // Live view: offline robots have no battery reading and are not "ready".
  const online = amrs.filter(a => !a.live || a.live.online);
  const withBattery = amrs.filter(a => !a.live || a.live.batteryKnown);
  const avgSoc = withBattery.length ? withBattery.reduce((sum, a) => sum + a.battery.soc, 0) / withBattery.length : 0;

  const selfStopped = amrs.filter(a => a.estop.self).length;
  const lowBattery = withBattery.filter(a => a.battery.soc < 30).length;
  const queued = active.filter(t => t.status === TaskStatus.QUEUED).length;
  // Everything behind the status chip, spelled out (shown when the chip is clicked).
  const vda = useSystem(st => (st.snap?.mode === 'vda' ? st.snap.vda : null));
  const name = (a: { id: string; name: string }) => a.name || a.id;
  const reasons: { tone: Tone; text: string }[] = [];
  if (fleet.connection.status !== 'connected') reasons.push({ tone: fleet.connection.status === 'connecting' ? 'warn' : 'err', text: `Dashboard data: ${fleet.connection.status}${fleet.connection.detail ? ` - ${fleet.connection.detail}` : ''}` });
  if (fleet.estop) reasons.push({ tone: 'err', text: 'Global emergency stop is active' });
  for (const a of amrs.filter(x => x.estop.self)) reasons.push({ tone: 'err', text: `${name(a)}: E-STOP` });
  for (const a of amrs.filter(x => effectiveStatus(x) === AmrStatus.ERROR)) reasons.push({ tone: 'err', text: `${name(a)}: error state` });
  for (const a of withBattery.filter(x => x.battery.soc < 30))
    reasons.push({ tone: 'warn', text: `${name(a)}: low battery ${Math.round(a.battery.soc)}% (under 30%) - charge before long runs` });
  const queuedTasks = active.filter(t => t.status === TaskStatus.QUEUED);
  if (queuedTasks.length) reasons.push({ tone: 'warn', text: `${queuedTasks.length} task(s) queued, waiting for a robot: ${queuedTasks.slice(0, 6).map(t => t.id).join(', ')}${queuedTasks.length > 6 ? ', …' : ''}` });
  const client = (c: { running: boolean; mqtt: string | null }) => (!c.running ? 'not running' : c.mqtt === 'connected' ? 'connected' : 'not connected');
  if (vda && !vda.starting && (!vda.broker || client(vda.talker) !== 'connected' || client(vda.listener) !== 'connected'))
    reasons.push({ tone: 'err', text: `VDA 5050 link: broker ${vda.broker ? 'up' : 'DOWN'}, talker ${client(vda.talker)}, listener ${client(vda.listener)} - robots cannot be commanded` });
  const notes = amrs.filter(a => a.live && !a.live.online).map(a => `${name(a)}: offline (stack off, charging, or no Wi-Fi)`);

  let sys: { tone: Tone; text: string; detail: string };
  if (fleet.connection.status === 'connecting') sys = { tone: 'warn', text: 'Connecting', detail: fleet.connection.detail };
  else if (fleet.connection.status !== 'connected') sys = { tone: 'err', text: 'Disconnected', detail: fleet.connection.detail };
  else if (fleet.estop) sys = { tone: 'err', text: 'Fleet stopped', detail: 'Global emergency stop is active' };
  else if (selfStopped || statuses.includes(AmrStatus.ERROR))
    sys = { tone: 'err', text: `${selfStopped} robot E-STOP`, detail: 'One or more robots are emergency-stopped' };
  else if (lowBattery || queued)
    sys = { tone: 'warn', text: 'Attention', detail: [lowBattery && `${lowBattery} low battery`, queued && `${queued} queued task(s)`].filter(Boolean).join(' · ') };
  else sys = { tone: 'ok', text: 'All systems normal', detail: 'All systems nominal' };

  return (
    <header className={`hdr${fleet.estop ? ' fleet-estop' : ''}`}>
      <div className="brand">
        <svg className="logo" viewBox="0 0 24 24" width="26" height="26" aria-hidden="true">
          <rect x="2" y="2" width="20" height="20" rx="6" />
          <circle cx="9" cy="12" r="2" />
          <circle cx="15" cy="12" r="2" />
        </svg>
        <div>
          <div className="brand-name">Fleet Control</div>
          <div className="brand-site">{map ? `${map.name} · ${map.level}` : 'Loading site…'}</div>
        </div>
      </div>
      {!isDemo() && <ModeSwitch />}
      {!isDemo() && <SiteSwitch />}

      <StatusChip sys={sys} reasons={reasons} notes={notes} />

      <div className="stats">
        <Stat label={amrs.some(a => a.live) ? 'Robots online' : 'Robots ready'} value={`${online.filter(a => !isStopped(a)).length}/${amrs.length}`} tone={amrs.some(a => a.live) && online.length ? 'ok' : undefined} />
        <Stat label={amrs.some(a => a.live) ? 'Moving' : 'Working'} value={String(working)} />
        <Stat label="Active tasks" value={String(active.length)} />
        <Stat label="In auction" value={String(auctions)} tone={auctions ? 'warn' : undefined} />
        <Stat label="Avg battery" value={withBattery.length ? `${Math.round(avgSoc)}%` : '—'} tone={withBattery.length && avgSoc < 40 ? 'warn' : undefined} />
      </div>

      <div className="hdr-right">
        <div className="src" title={fleet.connection.detail}>
          <span className="src-name">{fleet.connection.source === 'mock' ? 'Simulated data' : fleet.connection.source === 'live' ? 'Live fleet' : fleet.connection.source}</span>
          {adapter.capabilities.demoTraffic && adapter.setDemoTraffic && (
            <label className="switch" title="Automatically generate patrol tasks">
              <input type="checkbox" checked={fleet.demoTraffic} onChange={e => adapter.setDemoTraffic!(e.target.checked)} />
              <span className="switch-track" aria-hidden="true" />
              Demo tasks
            </label>
          )}
        </div>
        <button className={`btn btn-sm ${isDemo() ? 'btn-primary' : 'btn-ghost'}`} onClick={() => setDemo(!isDemo())} title={isDemo() ? 'Leave the simulator' : 'Try the dashboard on a simulated fleet'}>
          {isDemo() ? 'Exit demo' : 'Demo'}
        </button>
        {!isDemo() && <FleetControl />}
        <Clock />
        <SystemToggle />
        {adapter.capabilities.devTools ? <DevToggle /> : <TerminalsToggle />}
        <GlobalActions />
      </div>
    </header>
  );
}

function DevToggle() {
  const devOpen = useUi(s => s.devOpen);
  const setDevOpen = useUi(s => s.setDevOpen);
  return (
    <button className={`btn ${devOpen ? 'btn-primary' : 'btn-ghost'}`} onClick={() => setDevOpen(!devOpen)} title="Manual Nav2 goal and pose estimate per robot">
      Developer
    </button>
  );
}

function SystemToggle() {
  const open = useUi(s => s.systemOpen);
  const setOpen = useUi(s => s.setSystemOpen);
  return (
    <button className={`btn ${open ? 'btn-primary' : 'btn-ghost'}`} onClick={() => setOpen(!open)} title="Start and stop the robot stacks and Open-RMF">
      System
    </button>
  );
}

/**
 * One control for starting and stopping the fleet: its label follows the state (Start fleet → Starting… →
 * Fleet 4/5 on → Stopping…) and it always opens the same Fleet control window.
 */
function FleetControl() {
  const setFleetDialog = useUi(s => s.setFleetDialog);
  const connect = useSystem(s => s.connect);
  useEffect(() => connect(), [connect]);
  const telemetry = useSystem(s => s.telemetry);
  const snap = useSystem(s => s.snap);
  const link = useSystem(s => s.link);
  const total = Object.keys(telemetry?.robots ?? snap?.robots ?? {}).length || 5;
  const on = Object.values(telemetry?.robots ?? {}).filter(r => r.online).length;
  const fms = Object.values(snap?.fms ?? {});
  const rmfOn = fms.filter(p => p.running).length;
  const job = snap?.job && !snap.job.endedAt && snap.job.action !== 'status' ? snap.job : null;

  let cls = 'btn-start-fleet';
  let content = (
    <>
      <Play size={15} /> Start fleet
    </>
  );
  if (job) {
    cls = 'btn-fleet-busy';
    content = (
      <>
        <Loader2 size={15} className="spin" /> {job.action === 'start' ? 'Starting' : 'Stopping'} {job.robots.length} robot{job.robots.length === 1 ? '' : 's'}…
      </>
    );
  } else if (on > 0) {
    cls = 'btn-fleet-on';
    content = (
      <>
        <Power size={15} /> Fleet {on}/{total} on
      </>
    );
  }
  return (
    <div className="fleet-btns">
      <button
        className={`btn ${cls}`}
        disabled={link === 'down' && !on}
        onClick={() => setFleetDialog(true)}
        title={on ? 'Robots are running — open Fleet control to start more or stop them' : 'Choose robots and bring their stacks up'}
      >
        {content}
      </button>
      {(telemetry || snap) && (
        <span className="pill rmf-chip" data-tone={rmfOn === fms.length && rmfOn ? 'ok' : rmfOn ? 'warn' : 'idle'} title={fms.map(p => `${p.label}: ${p.running ? 'running' : 'stopped'}`).join('\n')}>
          RMF {rmfOn ? `${rmfOn}/${fms.length}` : 'off'}
        </span>
      )}
    </div>
  );
}

/** Live fleet: the developer section is the live terminals of every process. */
function TerminalsToggle() {
  const setOpen = useUi(s => s.setTerminalsOpen);
  return (
    <button className="btn btn-ghost" onClick={() => setOpen(true)} title="Live terminal output of every process: robot bringup, Nav2, routers, RMF, launcher">
      Developer
    </button>
  );
}
