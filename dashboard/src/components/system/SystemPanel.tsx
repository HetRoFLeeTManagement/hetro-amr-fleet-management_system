import { ChevronDown, ChevronRight, Loader2, Play, RefreshCw, Square } from 'lucide-react';
import { useEffect, useMemo, useRef, useState } from 'react';
import { jobRunning, stackHealth, systemCall, useSystem } from '../../state/systemStore';
import { StageTrack } from './StageTrack';
import { useUi } from '../../state/uiStore';
import { useConfirm } from '../common/Confirm';
import { fleetSink } from '../../state/fleetStore';
import type { EventLevel } from '../../core/models';

const toast = (level: EventLevel, message: string) => fleetSink.event({ level, message, at: Date.now() });

// Which robots each fleet adapter serves (fleet configs in ~/ros2_fleet/src/*_rmf_fleet).
const FLEET_ROBOTS: Record<string, string[]> = {
  // one adapter per Limo since 2026-10-07 (limo1_fleet, limo2_fleet)
  limo1: ['limo1'],
  limo2: ['limo2'],
  hiwonder: ['hiwonder1', 'hiwonder2'],
  turtlebot: ['turtlebot1'],
};

const SEL_KEY = 'fms.system.robots';
function loadSel(): string[] | null {
  try {
    const v = localStorage.getItem(SEL_KEY);
    return v ? JSON.parse(v) : null;
  } catch {
    return null;
  }
}
function saveSel(v: string[]) {
  try {
    localStorage.setItem(SEL_KEY, JSON.stringify(v));
  } catch {}
}

const ago = (t: number) => {
  const s = Math.round((Date.now() - t) / 1000);
  return s < 60 ? `${s}s ago` : `${Math.round(s / 60)} min ago`;
};

export function SystemPanel() {
  const confirm = useConfirm();
  const setSystemOpen = useUi(s => s.setSystemOpen);
  const link = useSystem(s => s.link);
  const snap = useSystem(s => s.snap);
  const connect = useSystem(s => s.connect);
  useEffect(() => connect(), [connect]);

  const robots = useMemo(() => Object.keys(snap?.robots ?? {}), [snap?.robots]);
  const [sel, setSel] = useState<string[] | null>(loadSel);
  const selected = (sel ?? robots).filter(r => robots.includes(r));
  const toggle = (r: string) => {
    const next = selected.includes(r) ? selected.filter(x => x !== r) : [...selected, r];
    setSel(next);
    saveSel(next);
  };

  const [fmsSel, setFmsSel] = useState<string[] | null>(null);
  const fmsNames = Object.keys(snap?.fms ?? {});
  // Default: core + adapters for fleets with at least one robot whose Nav2 is up.
  const fmsDefault = fmsNames.filter(
    n => snap?.fms[n].kind === 'core' || (FLEET_ROBOTS[n] ?? []).some(r => snap?.robots[r]?.status?.nav),
  );
  const fmsSelected = fmsSel ?? fmsDefault;
  const toggleFms = (n: string) => setFmsSel(fmsSelected.includes(n) ? fmsSelected.filter(x => x !== n) : [...fmsSelected, n]);

  const [showLog, setShowLog] = useState(false);
  const logRef = useRef<HTMLPreElement>(null);
  useEffect(() => {
    if (showLog && logRef.current) logRef.current.scrollTop = logRef.current.scrollHeight;
  }, [showLog, snap?.job?.log.length]);

  const busy = jobRunning(snap);
  const call = async (path: string, payload: object, ok: string) => {
    try {
      await systemCall(path, payload);
      toast('info', ok);
    } catch (e) {
      toast('err', (e as Error).message);
    }
  };

  const startAmrs = async () => {
    const live = selected.filter(r => (snap?.robots[r]?.status?.processes ?? 0) > 0);
    const ok = await confirm({
      title: `Start ${selected.length} robot stack${selected.length === 1 ? '' : 's'}?`,
      confirmLabel: 'Start robots',
      danger: live.length > 0,
      body: (
        <>
          <p className="modal-lead">Runs Fleet_Zenoh.sh start for {selected.join(', ')}.</p>
          <p>Robots must be parked on their docks: Nav2 starts localized at the dock pose.</p>
          {live.length > 0 && (
            <p>
              <strong>{live.join(', ')}</strong> {live.length === 1 ? 'is' : 'are'} already running and will be restarted. Any task in
              progress on {live.length === 1 ? 'it' : 'them'} is interrupted.
            </p>
          )}
        </>
      ),
    });
    if (ok) {
      setShowLog(true);
      await call('amr/start', { robots: selected }, `Starting ${selected.join(', ')}`);
    }
  };

  const stopAmrs = async () => {
    const ok = await confirm({
      title: `Stop ${selected.length} robot stack${selected.length === 1 ? '' : 's'}?`,
      confirmLabel: 'Stop robots',
      danger: true,
      body: (
        <>
          <p className="modal-lead">Stops drivers, Nav2 and the watchdog on {selected.join(', ')}.</p>
          <p>The laptop {snap?.mode === 'vda' ? 'MQTT broker and VDA 5050 bridge keep' : 'Zenoh router keeps'} running. RMF loses these robots until they are started again.</p>
          <p>The fleet adapter of a fleet with no other robot online is stopped too (hiwonder: only when both are off).</p>
        </>
      ),
    });
    if (ok) await call('amr/stop', { robots: selected }, `Stopping ${selected.join(', ')}`);
  };

  const stopFms = async () => {
    const ok = await confirm({
      title: 'Stop fleet management?',
      confirmLabel: 'Stop',
      danger: true,
      body: (
        <>
          <p className="modal-lead">Stops: {fmsSelected.map(n => snap?.fms[n]?.label ?? n).join(', ')}.</p>
          <p>Without their fleet adapter heartbeat, robot watchdogs halt any robot that is driving within 3 s.</p>
        </>
      ),
    });
    if (ok) await call('fms/stop', { components: fmsSelected }, 'Stopping fleet management');
  };

  if (link !== 'up' || !snap)
    return (
      <aside className="panel right" aria-label="System">
        <Head onBack={() => setSystemOpen(false)} />
        <div className="panel-scroll sys">
          <div className="note" data-tone={link === 'down' ? 'err' : 'warn'}>
            {link === 'down' ? 'Control server not reachable.' : 'Connecting to the control server…'}
          </div>
          <p className="hint">
            Start it on the hub laptop, next to the dashboard:
            <code className="cmd">cd dashboard && npm run control</code>
          </p>
        </div>
      </aside>
    );

  const job = snap.job;
  return (
    <aside className="panel right" aria-label="System">
      <Head onBack={() => setSystemOpen(false)} />
      <div className="panel-scroll sys">
        <section className="dev-section">
          <div className="sys-head">
            <div className="dev-label">Robots</div>
            <span
              className="pill"
              data-tone={snap.laptopRouter ? 'ok' : 'idle'}
              title={snap.mode === 'vda' ? 'Mosquitto MQTT broker on the laptop, port 1883' : 'Hub Zenoh router tcp/192.168.0.140:7447'}
            >
              {snap.mode === 'vda' ? 'MQTT broker' : 'Laptop router'} {snap.laptopRouter ? 'up' : 'down'}
            </span>
          </div>

          <ul className="stack-list">
            {robots.map(r => {
              const rs = snap.robots[r];
              const h = stackHealth(rs);
              return (
                <li key={r} className="stack">
                  <div className="stack-top">
                    <label className="stack-name">
                      <input type="checkbox" checked={selected.includes(r)} disabled={busy} onChange={() => toggle(r)} />
                      {r}
                    </label>
                    <span className="pill" data-tone={h.tone}>
                      {h.text}
                    </span>
                  </div>
                  <StageTrack robot={r} stages={snap.stages} states={rs.stages} />
                  <div className="stack-detail" data-tone={rs.result === 'fail' ? 'err' : undefined}>
                    {rs.detail ||
                      (rs.status
                        ? rs.status.reachable === false
                          ? `not reachable · ${ago(rs.status.at)}`
                          : `${rs.status.processes ?? 0} processes · Nav2 ${rs.status.nav ? 'active' : 'down'} · watchdog ${rs.status.watchdog ? 'on' : 'off'} · ${ago(rs.status.at)}`
                        : 'status not checked yet')}
                  </div>
                </li>
              );
            })}
          </ul>

          <div className="composer-actions">
            <button className="btn btn-sm" disabled={busy} onClick={() => call('amr/status', { robots }, 'Checking robot status…')} title="Fleet_Zenoh.sh status">
              <RefreshCw size={14} className={busy && job?.action === 'status' ? 'spin' : undefined} /> Status
            </button>
            <button className="btn btn-sm" disabled={busy || !selected.length} onClick={stopAmrs}>
              <Square size={13} /> Stop
            </button>
            <button className="btn btn-sm btn-primary" disabled={busy || !selected.length} onClick={startAmrs}>
              {busy && job?.action === 'start' ? <Loader2 size={14} className="spin" /> : <Play size={14} />} Start AMRs ({selected.length})
            </button>
          </div>

          {job && (
            <div className="job">
              <button className="btn-link job-toggle" onClick={() => setShowLog(!showLog)}>
                {showLog ? <ChevronDown size={14} /> : <ChevronRight size={14} />}
                Launcher output · {job.action} {job.endedAt ? `finished (exit ${job.exitCode})` : 'running…'}
              </button>
              {showLog && (
                <pre ref={logRef} className="job-log">
                  {job.log.join('\n')}
                </pre>
              )}
            </div>
          )}
        </section>

        <section className="dev-section">
          <div className="sys-head">
            <div className="dev-label">Fleet management (Open-RMF)</div>
            {snap.fmsBusy && <Loader2 size={14} className="spin" />}
          </div>
          <p className="hint">Starts in order: traffic schedule → dispatcher → fleet adapters. Start the robots first.</p>
          <ul className="stack-list">
            {fmsNames.map(n => {
              const p = snap.fms[n];
              const tone = p.running ? (p.ready ? 'ok' : 'warn') : 'idle';
              return (
                <li key={n} className="stack">
                  <div className="stack-top">
                    <label className="stack-name">
                      <input type="checkbox" checked={fmsSelected.includes(n)} disabled={snap.fmsBusy} onChange={() => toggleFms(n)} />
                      {p.label}
                    </label>
                    <span className="pill" data-tone={tone}>
                      {p.running ? (p.ready ? 'Running' : 'Starting') : 'Stopped'}
                    </span>
                  </div>
                  <div className="stack-detail">{p.detail}</div>
                </li>
              );
            })}
          </ul>
          <div className="composer-actions">
            <button className="btn btn-sm" disabled={snap.fmsBusy || !fmsSelected.length} onClick={stopFms}>
              <Square size={13} /> Stop
            </button>
            <button
              className="btn btn-sm btn-primary"
              disabled={snap.fmsBusy || !fmsSelected.length}
              onClick={() => call('fms/start', { components: fmsSelected }, 'Starting fleet management')}
            >
              <Play size={14} /> Start FMS ({fmsSelected.length})
            </button>
          </div>
        </section>
      </div>
    </aside>
  );
}

function Head({ onBack }: { onBack: () => void }) {
  return (
    <div className="panel-head">
      <h2>System</h2>
      <span className="muted">robots & RMF</span>
      <button className="btn btn-sm head-actions" onClick={onBack}>
        Back to tasks
      </button>
    </div>
  );
}
