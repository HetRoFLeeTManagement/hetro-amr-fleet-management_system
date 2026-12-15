import { ArrowRight, Loader2, RefreshCw } from 'lucide-react';
import { useEffect, useRef } from 'react';
import type { EventLevel } from '../../core/models';
import { fleetSink } from '../../state/fleetStore';
import { systemCall, useSystem, type CommMode, type ReachReport } from '../../state/systemStore';
import { useConfirm } from '../common/Confirm';

const toast = (level: EventLevel, message: string) => fleetSink.event({ level, message, at: Date.now() });

export const MODE_LABEL: Record<CommMode, string> = { zenoh: 'Zenoh', 'zenoh-select': 'Zenoh select', vda: 'VDA 5050' };
const MODE_HINT: Record<CommMode, string> = {
  zenoh: 'rmw_zenoh: every robot\'s ROS graph is linked to the laptop router (Fleet_Zenoh.sh). All robot topics reach the laptop.',
  'zenoh-select':
    'rmw_zenoh, but each robot router only lets what Open-RMF needs cross the Wi-Fi (pose, status/battery, Nav2 goals, RMF heartbeat, limo2 jack, the robot\'s own TF). Lidar scans, costmaps, Nav2 internals and other robots\' TF stay on the robot, so the dashboard shows less live detail.',
  vda: 'VDA 5050 over MQTT: ROS stays on each robot, only VDA 5050 messages cross the Wi-Fi (Fleet_VDA.sh). Pose, speed, battery, jack, tasks and Nav2 goals are available; lidar scans, costmaps and Nav2 plans are not.',
};

/**
 * Top-left choice of how the laptop talks to the robots. Switching restarts every robot stack in the other
 * mode, so the server only allows it when every running robot stands on its dock in its initial pose.
 */
export function ModeSwitch() {
  const connect = useSystem(s => s.connect);
  useEffect(() => connect(), [connect]);
  const snap = useSystem(s => s.snap);
  const link = useSystem(s => s.link);
  const confirm = useConfirm();

  // a failed switch is reported once
  const shownError = useRef(0);
  useEffect(() => {
    const e = snap?.modeError;
    if (e && e.at !== shownError.current) {
      shownError.current = e.at;
      toast('err', `Switch to ${MODE_LABEL[e.to]} mode failed: ${e.message}`);
    }
  }, [snap?.modeError]);

  const mode = snap?.mode ?? null;
  const sw = snap?.modeSwitch ?? null;

  const choose = async (to: CommMode) => {
    if (!snap || to === mode || sw) return;
    if (mode) {
      const blockers = snap.modeBlockers ?? [];
      if (blockers.length) {
        await confirm({
          title: `Cannot switch to ${MODE_LABEL[to]} yet`,
          confirmLabel: 'OK',
          body: (
            <>
              <p className="modal-lead">Wait until nothing is in progress:</p>
              <ul className="mode-blockers">
                {blockers.map(b => (
                  <li key={b}>{b}</li>
                ))}
              </ul>
            </>
          ),
        });
        return;
      }
      const warnings = snap.modeWarnings ?? [];
      const ok = await confirm({
        title: `Switch to ${MODE_LABEL[to]} mode?`,
        confirmLabel: 'All AMRs are parked at their docks — switch',
        cancelLabel: 'Cancel',
        danger: true,
        body: (
          <>
            <p className="modal-lead">{MODE_HINT[to]}</p>
            <p>
              <strong>Before switching, make sure every AMR is parked at its own dock in its initial pose.</strong> The robots
              restart in the new mode from there.
            </p>
            {warnings.length > 0 && (
              <>
                <p>The dashboard cannot confirm this right now:</p>
                <ul className="mode-blockers">
                  {warnings.map(w => (
                    <li key={w}>{w}</li>
                  ))}
                </ul>
              </>
            )}
            <ol className="mode-steps">
              <li>Stops Open-RMF (schedule, dispatcher, fleet adapters).</li>
              <li>Stops the {MODE_LABEL[mode]} robot stacks that are running (robots stay on their docks).</li>
              {mode === 'vda' && <li>Stops the laptop's VDA 5050 bridge.</li>}
              <li>Reconnects the dashboard in {MODE_LABEL[to]} mode{to === 'vda' ? ' and starts the VDA 5050 bridge' : ''}.</li>
            </ol>
            <p>Then start the robots again from Fleet control — they come up in {MODE_LABEL[to]} mode.</p>
          </>
        ),
      });
      if (!ok) return;
    }
    try {
      const res = await systemCall<{ text: string }>('mode', { mode: to, confirmParked: true });
      toast('info', res.text);
    } catch (e) {
      toast('err', (e as Error).message);
    }
  };

  const blocked = !!mode && (snap?.modeBlockers?.length ?? 0) > 0;
  return (
    <div className="mode-switch" data-unset={snap && !mode ? '' : undefined}>
      <div className="mode-seg" role="radiogroup" aria-label="Robot communication">
        {(['zenoh', 'zenoh-select', 'vda'] as CommMode[]).map(m => (
          <button
            key={m}
            role="radio"
            aria-checked={mode === m}
            className="mode-btn"
            data-active={mode === m || undefined}
            disabled={!snap || link !== 'up' || !!sw}
            onClick={() => choose(m)}
            title={
              mode === m
                ? `${MODE_LABEL[m]} mode is active. ${MODE_HINT[m]}`
                : mode && blocked
                  ? `Switch to ${MODE_LABEL[m]} needs every robot on its dock:\n${snap!.modeBlockers.join('\n')}`
                  : `${MODE_HINT[m]}`
            }
          >
            {sw?.to === m && <Loader2 size={12} className="spin" />}
            {MODE_LABEL[m]}
          </button>
        ))}
      </div>
      <span className="mode-sub">{sw ? sw.step : !snap ? 'connecting…' : mode ? 'communication' : 'choose how to talk to the robots'}</span>
    </div>
  );
}

type Tone = 'ok' | 'warn' | 'err' | 'idle';
const nodeTone = (n: { running: boolean; mqtt: string | null }): Tone => (!n.running ? 'idle' : n.mqtt === 'connected' ? 'ok' : n.mqtt === 'lost' ? 'err' : 'warn');
const nodeText = (n: { running: boolean; mqtt: string | null }) => (!n.running ? 'not running' : n.mqtt === 'connected' ? 'connected' : n.mqtt === 'lost' ? 'reconnecting' : 'starting');

/** VDA 5050 mode: MQTT broker → laptop clients → robot clients, as one compact chain. */
export function VdaLinkChain({ reach, robots }: { reach: ReachReport | null; robots: string[] }) {
  const snap = useSystem(s => s.snap);
  const telemetry = useSystem(s => s.telemetry);
  const v = snap?.vda;
  if (!v) return null;
  const listenerData = telemetry?.vdaListenerS != null && telemetry.vdaListenerS < 5;
  const robotsOnline = robots.filter(r => telemetry?.robots[r]?.vda?.connection === 'ONLINE' && telemetry.robots[r].vda!.online).length;
  const robotsLinked = robots.filter(r => reach?.robots[r]?.zenohLinked).length;
  const bridgeDown = !v.talker.running && !v.listener.running;

  const startBridge = async () => {
    try {
      toast('info', (await systemCall<{ text: string }>('vda/bridge')).text);
    } catch (e) {
      toast('err', (e as Error).message);
    }
  };

  return (
    <div className="vda-chain" aria-label="VDA 5050 link">
      <span className="conn-item" data-tone={v.broker ? 'ok' : 'err'} title="Mosquitto on the laptop, port 1883 (systemctl status mosquitto)">
        <span className="dot" /> MQTT broker {v.broker ? 'up' : 'down'}
      </span>
      <ArrowRight size={13} className="vda-arrow" />
      <span className="conn-item" data-tone={nodeTone(v.talker)} title="vda5050_talker: RMF / dashboard commands → VDA 5050 order, instantActions, heartbeat">
        <span className="dot" /> Laptop talker {nodeText(v.talker)}
      </span>
      <span className="conn-item" data-tone={!v.listener.running ? 'idle' : listenerData ? 'ok' : nodeTone(v.listener)} title="vda5050_listener: robots' state / visualization / connection → laptop ROS topics">
        <span className="dot" /> Laptop listener {v.listener.running && listenerData ? 'publishing' : nodeText(v.listener)}
      </span>
      <ArrowRight size={13} className="vda-arrow" />
      <span className="conn-item" data-tone={robotsOnline ? 'ok' : robotsLinked ? 'warn' : 'idle'} title="Robots whose VDA 5050 node is connected to the broker and sending state">
        <span className="dot" /> Robot clients {robotsOnline}/{robots.length} online
      </span>
      <span className="grow" />
      {(v.starting || bridgeDown) && (
        <button className="btn btn-xs" disabled={v.starting} onClick={startBridge} title={`ros2 launch fleet_vda5050_bridge bridge.launch.py (log: ${v.log})`}>
          {v.starting ? <Loader2 size={12} className="spin" /> : <RefreshCw size={12} />} {v.starting ? 'Starting bridge…' : 'Start bridge'}
        </button>
      )}
      {v.external && <span className="muted vda-note">bridge started outside the dashboard</span>}
    </div>
  );
}

/** One robot's VDA 5050 link, for its row in Fleet control. */
export function VdaRobotLink({ robot, linked }: { robot: string; linked: boolean }) {
  const t = useSystem(s => s.telemetry?.robots[robot]);
  const v = t?.vda;
  let tone: Tone = 'idle';
  let text = 'VDA 5050: robot node not connected';
  if (v?.connection === 'ONLINE' && v.online) {
    tone = 'ok';
    text = `VDA 5050: online${v.lastHeardS != null ? ` · heard ${v.lastHeardS.toFixed(1)} s ago` : ''}`;
  } else if (v?.connection === 'CONNECTIONBROKEN') {
    tone = 'err';
    text = 'VDA 5050: connection broken (robot lost the broker)';
  } else if (v?.connection === 'ONLINE' || linked) {
    tone = 'warn';
    text = 'VDA 5050: MQTT connected, no state yet';
  } else if (v?.connection === 'OFFLINE') text = 'VDA 5050: robot node stopped';
  return (
    <>
      <span className="conn-item" data-tone={tone}>
        <span className="dot" />
        {text}
      </span>
      {!!v?.lost && <span className="conn-item" data-tone="warn">{v.lost} lost msgs</span>}
      {!!v?.errors.length && (
        <span className="conn-item" data-tone="err" title="VDA 5050 errors in the robot's state">
          {v.errors.join(', ')}
        </span>
      )}
    </>
  );
}
