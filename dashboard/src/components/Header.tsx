import { useEffect, useState } from 'react';
import { AmrStatus, TaskStatus, effectiveStatus, isStopped, type Tone } from '../core/models';
import { useFleet } from '../state/fleetStore';
import { useActiveTasks, useAdapter, useAmrList } from '../state/hooks';
import { GlobalActions } from './controls/GlobalControls';
import { useUi } from '../state/uiStore';

function Clock() {
  const [now, setNow] = useState(() => new Date());
  useEffect(() => {
    const id = setInterval(() => setNow(new Date()), 1000);
    return () => clearInterval(id);
  }, []);
  return <time className="clock">{now.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false })}</time>;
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
  const working = statuses.filter(s => s === AmrStatus.EXECUTING || s === AmrStatus.DISPATCHED).length;
  const auctions = active.filter(t => t.status === TaskStatus.ALLOCATING || t.status === TaskStatus.BIDDING).length;
  const avgSoc = amrs.length ? amrs.reduce((sum, a) => sum + a.battery.soc, 0) / amrs.length : 0;

  const selfStopped = amrs.filter(a => a.estop.self).length;
  const lowBattery = amrs.filter(a => a.battery.soc < 30).length;
  const queued = active.filter(t => t.status === TaskStatus.QUEUED).length;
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

      <div className="sys-chip" data-tone={sys.tone} title={sys.detail}>
        <span className="dot" />
        {sys.text}
      </div>

      <div className="stats">
        <Stat label="Robots ready" value={`${amrs.filter(a => !isStopped(a)).length}/${amrs.length}`} />
        <Stat label="Working" value={String(working)} />
        <Stat label="Active tasks" value={String(active.length)} />
        <Stat label="In auction" value={String(auctions)} tone={auctions ? 'warn' : undefined} />
        <Stat label="Avg battery" value={`${Math.round(avgSoc)}%`} tone={avgSoc < 40 ? 'warn' : undefined} />
      </div>

      <div className="hdr-right">
        <div className="src" title={fleet.connection.detail}>
          <span className="src-name">{fleet.connection.source === 'mock' ? 'Simulated data' : fleet.connection.source}</span>
          {adapter.capabilities.demoTraffic && adapter.setDemoTraffic && (
            <label className="switch" title="Automatically generate patrol tasks">
              <input type="checkbox" checked={fleet.demoTraffic} onChange={e => adapter.setDemoTraffic!(e.target.checked)} />
              <span className="switch-track" aria-hidden="true" />
              Demo tasks
            </label>
          )}
        </div>
        <Clock />
        {adapter.capabilities.devTools && <DevToggle />}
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
