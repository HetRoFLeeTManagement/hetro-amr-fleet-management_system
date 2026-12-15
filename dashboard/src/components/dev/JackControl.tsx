import { ArrowDown, ArrowUp, ChevronsDown, ChevronsUp, CircleCheck, Home, RotateCcw, X } from 'lucide-react';
import { useEffect, useRef, useState } from 'react';
import type { EventLevel } from '../../core/models';
import { fleetSink } from '../../state/fleetStore';
import { systemCall, useSystem } from '../../state/systemStore';
import { useConfirm } from '../common/Confirm';

/**
 * Payload jack of one robot (limo2 screw jack, served by ~/esp32_jack/jack_server.py on the robot).
 *
 * - Lower to 0 / Raise to 1: the same rule-checked full sequence RMF uses (DOWN only from 1, UP only from 0);
 *   the jack server saves the new state itself.
 * - Re-zero: HOLD the arrows - the jack moves at 60 % while the button is held (keep-alive every 150 ms; the
 *   jack server stops the motor 0.4 s after the last one, so a closed tab or a lost link can never leave it
 *   running). Any jog makes the saved state UNKNOWN. When the jack sits at the bottom, "Jack is at zero - save"
 *   stores state 0 on limo2 (the saved state lives in the jack server: the ESP32 forgets everything on reboot).
 */
const KEEPALIVE_MS = 150;
/** Robots that carry a jack (fleet_bridge.py JACK_ROBOTS). */
export const JACK_ROBOTS = ['limo2'];

const STATE_TEXT: Record<string, { label: string; tone: string; hint: string }> = {
  '0': { label: 'DOWN (0)', tone: 'ok', hint: 'At zero · ready for deliveries.' },
  '1': { label: 'UP (1)', tone: 'warn', hint: 'Raised / carrying. limo2 takes no new delivery until it is lowered.' },
  UNKNOWN: { label: 'UNKNOWN', tone: 'err', hint: 'Position not trusted - automatic moves are blocked. Re-zero it.' },
  MOVING_UP: { label: 'moving up', tone: 'info', hint: 'Full UP sequence running.' },
  MOVING_DOWN: { label: 'moving down', tone: 'info', hint: 'Full DOWN sequence running.' },
  OFFLINE: { label: 'ESP32 offline', tone: 'err', hint: 'The jack server cannot reach the ESP32 (USB).' },
};
const NO_SERVER = { label: 'no jack server', tone: 'idle', hint: 'No jack state from limo2 - robot off, its stack (payload server) not started, or the dashboard bridge is old (restart npm run control).' };

/** Short label + tone of a jack_state value (for the robot card header). */
export function jackLabel(state: string | undefined, stale = false) {
  const st = stale || !state ? undefined : STATE_TEXT[state];
  return st ? { label: st.label, tone: st.tone } : { label: NO_SERVER.label, tone: NO_SERVER.tone };
}

const toast = (level: EventLevel, message: string) => fleetSink.event({ level, message, at: Date.now() });

/** quiet: no success toast (jog keep-alives); errors are shown once per hold (see startJog). */
async function jack(robot: string, action: string, quiet = false, onError?: (m: string) => void) {
  try {
    const r = await systemCall<{ text: string }>('jack', { robot, action });
    if (!quiet) toast('ok', r.text);
    return true;
  } catch (e) {
    (onError ?? (m => toast('err', m)))((e as Error).message);
    return false;
  }
}

/** compact: rendered inside the robot's card in the left Robots panel. */
export function JackControl({ robot, compact = false }: { robot: string; compact?: boolean }) {
  const confirm = useConfirm();
  const info = useSystem(s => s.telemetry?.robots[robot]?.jack ?? null);
  const [rezero, setRezero] = useState(false);
  const [held, setHeld] = useState<'up' | 'down' | null>(null);
  const [busy, setBusy] = useState(false);
  const timer = useRef<number | null>(null);

  const stopJog = () => {
    if (timer.current != null) {
      window.clearInterval(timer.current);
      timer.current = null;
      jack(robot, 'jog_stop', true);
    }
    setHeld(null);
  };
  const startJog = (dir: 'up' | 'down') => {
    if (timer.current != null) return;
    setHeld(dir);
    let shown = false; // one error toast per hold, not one every 150 ms
    const once = (m: string) => {
      if (!shown) toast('err', m);
      shown = true;
    };
    jack(robot, `jog_${dir}`, true, once);
    timer.current = window.setInterval(() => jack(robot, `jog_${dir}`, true, once), KEEPALIVE_MS);
  };
  // never leave a jog running when the panel closes or the tab is hidden
  useEffect(() => {
    const onHide = () => document.hidden && stopJog();
    document.addEventListener('visibilitychange', onHide);
    window.addEventListener('blur', stopJog);
    return () => {
      document.removeEventListener('visibilitychange', onHide);
      window.removeEventListener('blur', stopJog);
      stopJog();
    };
  }, [robot]); // eslint-disable-line react-hooks/exhaustive-deps

  const state = !info || info.stale ? 'NO_SERVER' : info.state;
  const st = STATE_TEXT[state] ?? NO_SERVER;
  const online = state !== 'NO_SERVER' && state !== 'OFFLINE';
  const moving = state === 'MOVING_UP' || state === 'MOVING_DOWN';
  // VDA 5050 mode: the laptop bridge carries only pick / drop (= full UP / DOWN); jog, mark and home are not
  // part of VDA 5050, so those need Zenoh mode (or ~/esp32_jack/jack_rezero.py on limo2).
  const vda = useSystem(s => s.snap?.mode ?? null) === 'vda';
  const VDA_ONLY = 'Not available in VDA 5050 mode (only pick / drop cross MQTT) - switch to a Zenoh mode';
  const home = async () => {
    const ok = await confirm({
      title: `Home the ${robot} jack?`,
      confirmLabel: 'Home - drive to bottom switch',
      danger: true,
      body: (
        <p>
          Drives the jack DOWN until the bottom limit switch (firmware v5.2, cap 8 s) and saves state 0. Take any load off first; {robot} must be standing
          still and nothing may be under the plate.
        </p>
      ),
    });
    if (!ok) return;
    setBusy(true);
    await jack(robot, 'home');
    setBusy(false);
  };

  const full = async (dir: 'up' | 'down') => {
    const ok = await confirm({
      title: dir === 'down' ? `Lower the jack of ${robot} to 0?` : `Raise the jack of ${robot} to 1?`,
      confirmLabel: dir === 'down' ? 'Lower to 0' : 'Raise to 1',
      danger: true,
      body: (
        <p>
          Runs the complete {dir === 'up' ? 'UP sequence (stops on the top limit switch, cap 5.5 s)' : 'DOWN sequence (stops on the bottom limit switch, cap 4.7 s)'} and saves the new state. Only allowed from state{' '}
          {dir === 'up' ? '0' : '1'}; {robot} must be standing still{dir === 'down' ? ' and nothing must be pinched under the plate' : ''}.
        </p>
      ),
    });
    if (!ok) return;
    setBusy(true);
    await jack(robot, dir);
    setBusy(false);
  };
  const saveZero = async () => {
    stopJog();
    const ok = await confirm({
      title: 'Is the jack fully DOWN (at zero)?',
      confirmLabel: 'Yes - save state 0',
      danger: true,
      body: (
        <p>
          Only confirm after <strong>looking at the jack</strong>: it must sit at its lowest position. limo2 saves state 0, and every later automatic
          move (RMF deliveries, Raise / Lower) starts from it - a wrong value can drive the jack into its end stop.
        </p>
      ),
    });
    if (!ok) return;
    if (await jack(robot, 'mark_down')) setRezero(false);
  };
  const saveUp = async () => {
    stopJog();
    const ok = await confirm({
      title: 'Is the jack fully UP?',
      confirmLabel: 'Yes - save state 1',
      danger: true,
      body: <p>Only confirm after looking at the jack: it must be at its highest position. limo2 saves state 1.</p>,
    });
    if (ok && (await jack(robot, 'mark_up'))) setRezero(false);
  };

  const holdProps = (dir: 'up' | 'down') => ({
    onPointerDown: (e: React.PointerEvent<HTMLButtonElement>) => {
      e.currentTarget.setPointerCapture(e.pointerId);
      startJog(dir);
    },
    onPointerUp: stopJog,
    onPointerCancel: stopJog,
    onLostPointerCapture: stopJog,
    onContextMenu: (e: React.MouseEvent) => e.preventDefault(),
  });

  return (
    <section className={compact ? 'robot-jack-body' : 'dev-section jack'}>
      {!compact && <div className="dev-label">Payload jack · {robot}</div>}
      <div className="jack-state" data-tone={st.tone}>
        <strong>{st.label}</strong>
        <span>{st.hint}</span>
      </div>

      {vda && <p className="hint">VDA 5050 mode: deliveries and Raise / Lower work (VDA actions pick / drop); Home and Re-zero need a Zenoh mode.</p>}
      {!rezero ? (
        <div className="jack-actions">
          {state === '1' && (
            <button className="btn btn-sm btn-primary" disabled={!online || busy} onClick={() => full('down')} title="Full DOWN sequence, then state 0 is saved">
              <ChevronsDown size={15} /> Lower jack to 0
            </button>
          )}
          {state === '0' && (
            <button className="btn btn-sm" disabled={!online || busy} onClick={() => full('up')} title="Full UP sequence, then state 1 is saved">
              <ChevronsUp size={15} /> Raise jack
            </button>
          )}
          {state !== '0' && (
            <button className={`btn btn-sm${state === 'UNKNOWN' ? ' btn-primary' : ''}`} disabled={!online || moving || busy || vda} onClick={home} title={vda ? VDA_ONLY : 'Drive down to the bottom limit switch and save state 0'}>
              <Home size={14} /> Home jack
            </button>
          )}
          <button className="btn btn-sm" disabled={!online || moving || busy || vda} onClick={() => setRezero(true)} title={vda ? VDA_ONLY : 'Move the jack by hand to its lowest point and save that as 0'}>
            <RotateCcw size={14} /> Re-zero jack
          </button>
        </div>
      ) : (
        <div className="jack-rezero">
          <div className="jack-rezero-head">
            <span className="dev-label">Re-zero · hold an arrow to move (60 %)</span>
            <button className="icon-btn" aria-label="Close re-zero" onClick={() => (stopJog(), setRezero(false))}>
              <X size={14} />
            </button>
          </div>
          <div className="jack-hold">
            <button className={`btn jack-hold-btn${held === 'up' ? ' active' : ''}`} disabled={!online || moving} {...holdProps('up')}>
              <ArrowUp size={16} /> Hold: up
            </button>
            <button className={`btn jack-hold-btn${held === 'down' ? ' active' : ''}`} disabled={!online || moving} {...holdProps('down')}>
              <ArrowDown size={16} /> Hold: down
            </button>
          </div>
          <p className="hint">Moves only while held; stops 0.4 s after release (also if this tab closes or the Wi-Fi drops). Hold down until the jack is at its lowest point, then:</p>
          <button className="btn btn-sm btn-primary jack-save" disabled={!online || held != null || moving} onClick={saveZero}>
            <CircleCheck size={15} /> Jack is at zero - save state 0
          </button>
          <button className="btn-link jack-save-up" disabled={!online || held != null || moving} onClick={saveUp}>
            It is fully UP instead - save state 1
          </button>
        </div>
      )}

      {!compact && (
        <p className="topic-line">
          <code>/{robot}/jack_jog</code> · <code>/{robot}/jack_up|down</code> · <code>/{robot}/jack_mark_down|up</code> · <code>/{robot}/jack_home</code> · state <code>/{robot}/jack_state</code>
        </p>
      )}
    </section>
  );
}
