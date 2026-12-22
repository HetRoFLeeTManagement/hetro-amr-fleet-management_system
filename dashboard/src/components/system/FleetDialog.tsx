import { Loader2, Play, Power, RefreshCw, Square, Wifi, WifiOff } from 'lucide-react';
import { useEffect, useRef, useState } from 'react';
import type { EventLevel } from '../../core/models';
import { fleetSink } from '../../state/fleetStore';
import { fetchReach, jobRunning, stackHealth, systemCall, useSystem, type ReachReport } from '../../state/systemStore';
import { StageTrack } from './StageTrack';
import { MODE_LABEL, VdaLinkChain, VdaRobotLink } from './CommMode';
import { useConfirm } from '../common/Confirm';

const toast = (level: EventLevel, message: string) => fleetSink.event({ level, message, at: Date.now() });
const REACH_EVERY_MS = 5000;
// Which robots each fleet adapter serves (fleet configs in ~/ros2_fleet/src/*_rmf_fleet).
// One RMF adapter per Limo since 2026-10-07 (limo1_fleet, limo2_fleet) - keys = FMS names in control-server.mjs
const FLEET_ROBOTS: Record<string, string[]> = { limo1: ['limo1'], limo2: ['limo2'], hiwonder1: ['hiwonder1'], hiwonder2: ['hiwonder2'], turtlebot1: ['turtlebot1'] };

/**
 * One window for starting and stopping the whole system: robot stacks (Fleet_Zenoh.sh or Fleet_VDA.sh, by the
 * communication mode chosen top left) and Open-RMF. Each robot shows whether it is on the Fleet Wi-Fi and linked
 * to the laptop (Zenoh router, or in VDA 5050 mode the MQTT broker), and has its own Start / Stop; ticked robots
 * can be started or stopped together.
 */
export function FleetDialog({ onClose }: { onClose: () => void }) {
  const link = useSystem(s => s.link);
  const snap = useSystem(s => s.snap);
  const telemetry = useSystem(s => s.telemetry);
  const connect = useSystem(s => s.connect);
  useEffect(() => connect(), [connect]);

  const [reach, setReach] = useState<ReachReport | null>(null);
  const [checking, setChecking] = useState(false);
  const [reachErr, setReachErr] = useState('');
  const [sel, setSel] = useState<string[] | null>(null);
  const [thenRmf, setThenRmf] = useState(true);
  const pendingRmf = useRef<number | null>(null); // job id after which RMF should start
  const confirm = useConfirm();
  const [routerBusy, setRouterBusy] = useState(false);
  const restartRouter = async () => {
    const ok = await confirm({
      title: 'Restart the laptop Zenoh router?',
      danger: true,
      confirmLabel: 'Restart router',
      body: (
        <>
          <p className="modal-lead">Restarts robust_zenohd.sh on this laptop and reconnects the dashboard.</p>
          <p>
            Only with <strong>every robot stack stopped</strong>: restarting the hub while robots are linked makes them all
            reconnect at once, which can jam it. Afterwards start the robots again one by one. Use it when the router is down
            or stuck (e.g. after a laptop power loss).
          </p>
        </>
      ),
    });
    if (!ok) return;
    setRouterBusy(true);
    try {
      const res = await systemCall<{ text: string }>('laptop/router/restart', {});
      toast('info', res.text);
    } catch (e) {
      toast('err', (e as Error).message);
    } finally {
      setRouterBusy(false);
    }
  };

  const check = async () => {
    setChecking(true);
    try {
      setReach(await fetchReach());
      setReachErr('');
    } catch (e) {
      setReachErr((e as Error).message);
    } finally {
      setChecking(false);
    }
  };
  useEffect(() => {
    check();
    const id = setInterval(check, REACH_EVERY_MS); // routers linking up show live while robots start
    return () => clearInterval(id);
  }, []);

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => e.key === 'Escape' && onClose();
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [onClose]);

  const robots = Object.keys(snap?.robots ?? reach?.robots ?? {});
  const online = (r: string) => !!telemetry?.robots[r]?.online;
  // Online alone is not enough: after a stop with the wrong launcher the VDA node can still report while bringup and
  // Nav2 are dead (battery 0 %, no position). Proof that bringup runs:
  //  - VDA mode: odometry (the robot node sends velocity only with fresh odom; its battery value is filled in even
  //    without bringup, so battery does not count there)
  //  - Zenoh modes: odometry or the battery topic (Zenoh select carries no odom over Wi-Fi, but the battery topic
  //    comes straight from the bringup driver)
  const healthy = (r: string) => {
    const tp = telemetry?.robots[r]?.topics;
    return online(r) && ((tp?.odom ?? 0) > 0 || (snap?.mode !== 'vda' && (tp?.battery ?? 0) > 0));
  };
  const halfUp = (r: string) => online(r) && !healthy(r);
  const running = (r: string) => healthy(r) || !!reach?.robots[r]?.zenohLinked || (snap?.robots[r]?.status?.processes ?? 0) > 0;
  const onWifi = (r: string) => !!reach?.robots[r]?.wifi;
  const busy = jobRunning(snap);
  const job = snap?.job;
  const mode = snap?.mode ?? null;
  const vda = mode === 'vda';

  // Default selection: every robot that is on the Wi-Fi.
  useEffect(() => {
    if (!sel && reach) setSel(robots.filter(onWifi));
  }, [reach]); // eslint-disable-line react-hooks/exhaustive-deps
  const selected = (sel ?? []).filter(r => onWifi(r) || running(r));
  const toStart = selected.filter(r => onWifi(r) && !running(r));
  const toStop = selected.filter(running);
  const toggle = (r: string) => setSel(selected.includes(r) ? selected.filter(x => x !== r) : [...selected, r]);

  // RMF processes
  const fms = snap?.fms ?? {};
  const fmsRunning = Object.values(fms).filter(p => p.running).length;
  const fleetsUp = Object.keys(FLEET_ROBOTS).filter(f => FLEET_ROBOTS[f].some(online));

  const run = async (action: 'start' | 'stop', list: string[]) => {
    if (!list.length) return;
    try {
      const res = await systemCall<{ job: { id: number }; adapters?: string[] }>(`amr/${action}`, { robots: list });
      toast('info', `${action === 'start' ? 'Starting' : 'Stopping'} ${list.join(', ')}`);
      // the server stops the adapter of every fleet left without an online robot
      if (res.adapters?.length) toast('info', `Also stopping the ${res.adapters.map(f => `${f} adapter`).join(', ')} (no robot of that fleet left online)`);
      if (action === 'start' && thenRmf && fmsRunning === 0) pendingRmf.current = res.job.id;
    } catch (e) {
      toast('err', (e as Error).message);
    }
  };

  const startRmf = async (fleets = fleetsUp) => {
    const components = ['schedule', 'dispatcher', ...fleets];
    try {
      await systemCall('fms/start', { components });
      toast('info', `Starting RMF: schedule → dispatcher → ${fleets.length ? fleets.map(f => `${f} adapter`).join(', ') : 'no fleet adapters (no robots online)'}`);
    } catch (e) {
      toast('err', (e as Error).message);
    }
  };
  const adapterAction = async (fleet: string, action: 'start' | 'stop') => {
    try {
      await systemCall(`fms/${action}`, { components: [fleet] });
      toast('info', `${action === 'start' ? 'Starting' : 'Stopping'} the ${fleet} fleet adapter`);
    } catch (e) {
      toast('err', (e as Error).message);
    }
  };
  const scheduleUp = !!fms.schedule?.running && !!fms.dispatcher?.running;
  const stopRmf = async () => {
    try {
      await systemCall('fms/stop', { components: Object.keys(fms) });
      toast('info', 'Stopping RMF');
    } catch (e) {
      toast('err', (e as Error).message);
    }
  };

  // "Then start RMF": once the robot start job ends, start RMF for the fleets whose robots came up.
  useEffect(() => {
    if (pendingRmf.current == null || !job || job.id !== pendingRmf.current || !job.endedAt) return;
    pendingRmf.current = null;
    const ok = job.robots.filter(r => snap?.robots[r]?.result === 'ok');
    const fleets = Object.keys(FLEET_ROBOTS).filter(f => FLEET_ROBOTS[f].some(r => ok.includes(r)));
    if (fleets.length) startRmf(fleets);
    else toast('warn', 'No robot came up, so RMF was not started.');
  }, [job?.endedAt]); // eslint-disable-line react-hooks/exhaustive-deps

  return (
    <div className="modal-backdrop anim-fade" onMouseDown={e => e.target === e.currentTarget && onClose()}>
      <div className="modal modal-wide anim-pop" role="dialog" aria-modal="true" aria-labelledby="fleet-dialog-title">
        <div className="modal-head">
          <Power size={18} />
          <h2 id="fleet-dialog-title">Fleet control</h2>
          {mode && <span className="pill head-actions" data-tone="info">{MODE_LABEL[mode]} mode</span>}
          {reach && mode && (
            <span className="pill" data-tone={reach.laptopRouter ? 'ok' : 'warn'} title={vda ? 'Mosquitto MQTT broker on the laptop, port 1883' : 'Hub Zenoh router tcp/192.168.0.140:7447'}>
              {vda ? `MQTT broker ${reach.laptopRouter ? 'up' : 'down'}` : `Laptop router ${reach.laptopRouter ? 'up' : 'down — starts with the fleet'}`}
            </span>
          )}
          {mode && !vda && (
            <button
              className="btn btn-ghost btn-sm"
              disabled={routerBusy || busy || robots.some(running)}
              onClick={restartRouter}
              title={robots.some(running) ? "Stop the robot stacks first - restarting the hub while robots are linked jams it" : "Restart the laptop's Zenoh router (robust_zenohd.sh) and reconnect the dashboard"}
            >
              {routerBusy ? <Loader2 size={14} className="spin" /> : <RefreshCw size={14} />}
              Restart router
            </button>
          )}
        </div>

        <div className="modal-body fleet-dlg">
          {link === 'down' && (
            <div className="note" data-tone="err">
              Control server not reachable. On the laptop: <code>cd dashboard && npm run control</code>
            </div>
          )}
          {reachErr && <div className="note" data-tone="err">Connection check failed: {reachErr}</div>}
          {snap && !mode && (
            <div className="note" data-tone="warn">
              Choose how the laptop talks to the robots first — <strong>Zenoh</strong> or <strong>VDA 5050</strong>, top left.
            </div>
          )}

          {vda && (
            <>
              <div className="dlg-section-title">
                VDA 5050 link <span className="muted">MQTT broker → laptop clients → robot clients</span>
              </div>
              <VdaLinkChain reach={reach} robots={robots} />
            </>
          )}

          <div className="dlg-section-title">
            Robots{' '}
            <span className="muted">
              {vda ? 'Clock → Bringup → Nav2 → Watchdog → VDA 5050' : 'Clock → Router → Bringup → Nav2 → Watchdog'} · park robots on their docks before starting
            </span>
          </div>
          <ul className="stack-list">
            {robots.map(r => {
              const rr = reach?.robots[r];
              const rs = snap?.robots[r];
              const inJob = !!job && job.robots.includes(r) && job.action !== 'status';
              const showStages = rs && Object.values(rs.stages).some(s => s !== 'idle');
              const h = rs ? stackHealth(rs) : null;
              const isRunning = running(r);
              const pickable = onWifi(r) || isRunning;
              const pill =
                h && h.text === 'Starting'
                  ? h
                  : healthy(r)
                    ? { tone: 'ok' as const, text: 'Running' }
                    : halfUp(r)
                      ? { tone: 'warn' as const, text: 'Bringup down' }
                      : !isRunning && (!h || h.text === 'Unknown')
                    ? { tone: 'idle' as const, text: rr && !rr.wifi ? 'Unreachable' : 'Off' }
                    : h;
              return (
                <li key={r} className="stack" data-off={!pickable || undefined}>
                  <div className="stack-top">
                    <label className="stack-name" title={pickable ? undefined : 'Not found on the Fleet Wi-Fi — robot off or Wi-Fi not connected'}>
                      <input type="checkbox" checked={selected.includes(r)} disabled={busy || !pickable} onChange={() => toggle(r)} />
                      {r}
                      {rr?.fleet && <span className="muted">{rr.fleet}</span>}
                      {vda && snap?.stepRobots?.includes(r) && (
                        <span
                          className="tag-shared"
                          title="Shared robot: started step by step (bringup → Nav2 → watchdog → jack server → VDA 5050 node); Stop ends only what the dashboard started, never other people's processes on it"
                        >
                          shared · step start
                        </span>
                      )}
                    </label>
                    {pill && <span className="pill" data-tone={pill.tone}>{pill.text}</span>}
                    {pickable && (
                      <button
                        className={`btn btn-xs ${isRunning ? 'btn-stop-fleet' : 'btn-start-fleet'}`}
                        disabled={busy || link !== 'up' || !mode}
                        onClick={() => run(isRunning ? 'stop' : 'start', [r])}
                        title={isRunning ? `Stop ${r}'s stack` : `Start ${r}'s stack`}
                      >
                        {isRunning ? <Square size={11} /> : <Play size={12} />}
                        {isRunning ? 'Stop' : 'Start'}
                      </button>
                    )}
                  </div>
                  <div className="conn">
                    {!rr ? (
                      <span className="conn-item muted">
                        <Loader2 size={13} className="spin" /> checking…
                      </span>
                    ) : (
                      <>
                        <span className="conn-item" data-tone={rr.wifi ? 'ok' : 'err'}>
                          {rr.wifi ? <Wifi size={14} /> : <WifiOff size={14} />}
                          {rr.wifi ? `On Wi-Fi · ${rr.ip}` : 'Not on Wi-Fi — powered off or Wi-Fi not connected'}
                        </span>
                        {rr.wifi &&
                          (vda ? (
                            <VdaRobotLink robot={r} linked={rr.zenohLinked} />
                          ) : (
                            <span className="conn-item" data-tone={rr.zenohLinked ? 'ok' : 'idle'}>
                              <span className="dot" />
                              {rr.zenohLinked ? 'Zenoh: linked to laptop router' : 'Zenoh: robot router not running'}
                            </span>
                          ))}
                        {online(r) && telemetry?.robots[r]?.battery && (
                          <span className="conn-item" data-tone="info">
                            Battery {Math.round(telemetry.robots[r].battery!.soc)}%
                          </span>
                        )}
                      </>
                    )}
                  </div>
                  {showStages && rs && <StageTrack robot={r} stages={snap!.stages} states={rs.stages} />}
                  {inJob && rs?.detail && (
                    <div className="stack-detail" data-tone={rs.result === 'fail' ? 'err' : undefined}>
                      {rs.detail}
                    </div>
                  )}
                </li>
              );
            })}
          </ul>

          <div className="dlg-section-title">
            Fleet management (Open-RMF){' '}
            <span className="muted">
              {fmsRunning ? `${fmsRunning}/${Object.keys(fms).length} processes running` : 'not running'}
            </span>
          </div>
          <div className="rmf-row">
            {Object.entries(fms)
              .filter(([, p]) => p.kind === 'core')
              .map(([n, p]) => (
                <span key={n} className="conn-item" data-tone={p.running ? (p.ready ? 'ok' : 'warn') : 'idle'} title={p.detail}>
                  <span className="dot" />
                  {p.label}
                </span>
              ))}
            <span className="grow" />
            {fmsRunning ? (
              <button className="btn btn-xs btn-stop-fleet" disabled={snap?.fmsBusy || link !== 'up'} onClick={stopRmf}>
                <Square size={11} /> Stop RMF
              </button>
            ) : (
              <button
                className="btn btn-xs btn-start-fleet"
                disabled={snap?.fmsBusy || link !== 'up' || !fleetsUp.length}
                onClick={() => startRmf()}
                title={fleetsUp.length ? `schedule → dispatcher → ${fleetsUp.join(', ')} adapters` : 'Start robots first: adapters register only robots that are up'}
              >
                <Play size={12} /> Start RMF
              </button>
            )}
          </div>
          {/* Fleet adapters one by one: RMF only gives tasks to robots whose fleet adapter runs. */}
          <ul className="adapter-list">
            {Object.keys(FLEET_ROBOTS)
              .filter(f => fms[f])
              .map(f => {
                const p = fms[f];
                const up = FLEET_ROBOTS[f].filter(online);
                const tone = p.running ? (p.ready ? 'ok' : 'warn') : up.length ? 'warn' : 'idle';
                return (
                  <li key={f} className="adapter-row">
                    <span className="conn-item" data-tone={tone} title={p.detail}>
                      <span className="dot" />
                      {p.label}
                    </span>
                    <span className="muted adapter-robots">
                      {FLEET_ROBOTS[f].map(r => `${r} ${online(r) ? 'online' : 'off'}`).join(' · ')}
                      {!p.running && up.length > 0 && ' — robot up but gets no tasks until this adapter runs'}
                    </span>
                    {p.running ? (
                      <button className="btn btn-xs btn-stop-fleet" disabled={snap?.fmsBusy || link !== 'up'} onClick={() => adapterAction(f, 'stop')} title={`Stop only the ${f} fleet adapter: RMF stops giving tasks to ${FLEET_ROBOTS[f].join(', ')}`}>
                        <Square size={11} /> Stop
                      </button>
                    ) : (
                      <button
                        className="btn btn-xs btn-start-fleet"
                        disabled={snap?.fmsBusy || link !== 'up' || !scheduleUp}
                        onClick={() => adapterAction(f, 'start')}
                        title={!scheduleUp ? 'Start RMF first (traffic schedule + dispatcher)' : up.length ? `Start the ${f} fleet adapter` : `No ${f} robot is online: the adapter would register no robot`}
                      >
                        <Play size={12} /> Start
                      </button>
                    )}
                  </li>
                );
              })}
          </ul>
          <p className="hint">
            Start RMF starts the adapters of the fleets with an online robot only. Robots started later get their adapter automatically;
            stopping robots stops the adapter of a fleet once none of its robots is left online.
          </p>

          {busy && job && (
            <div className="note" data-tone="info">
              <Loader2 size={14} className="spin" />{' '}
              {job.action === 'status' ? 'Checking robot status…' : `${job.action === 'start' ? 'Starting' : 'Stopping'} ${job.robots.join(', ')}…`} You can close this window; it keeps going.
            </div>
          )}
        </div>

        <div className="modal-actions fleet-dlg-actions">
          <button className="btn btn-sm" disabled={busy} onClick={() => setSel(robots.filter(r => onWifi(r) || running(r)))}>
            Select all
          </button>
          <button className="btn btn-sm" disabled={busy} onClick={() => setSel([])}>
            Clear
          </button>
          <button className="btn btn-sm" onClick={check} disabled={checking} title={`Check Wi-Fi and ${vda ? 'MQTT' : 'Zenoh'} links again`}>
            <RefreshCw size={14} className={checking ? 'spin' : undefined} />
          </button>
          <label
            className="then-rmf"
            title={fmsRunning > 0 ? 'RMF already runs: the adapters of the robots that come up are started automatically' : 'When the robots are up, start the traffic schedule, dispatcher and the fleet adapters of the robots that came up'}
          >
            <input type="checkbox" checked={thenRmf || fmsRunning > 0} onChange={e => setThenRmf(e.target.checked)} disabled={fmsRunning > 0} /> {fmsRunning > 0 ? 'adapters follow the robots' : 'then start RMF'}
          </label>
          <span className="grow" />
          <button className="btn btn-stop-fleet" disabled={busy || !toStop.length || link !== 'up' || !mode} onClick={() => run('stop', toStop)}>
            <Square size={13} /> Stop {toStop.length || ''}
          </button>
          <button className="btn btn-start-fleet" disabled={busy || !toStart.length || link !== 'up' || !mode} onClick={() => run('start', toStart)}>
            <Play size={14} /> Start {toStart.length || ''}
          </button>
        </div>
      </div>
    </div>
  );
}
