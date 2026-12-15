import type { Pose } from '../core/models';

// Pose samples arrive at the telemetry rate; the map renders at display rate, outside React.
//
// Live robots send STAMPED samples (the robot's TF time, NTP-synced): they are kept in a short buffer and
// played back PLAYBACK_DELAY_MS behind real time, interpolating between the two samples around the render
// time. Motion then follows the robot's real timing instead of the irregular arrival times over Wi-Fi, and
// repeated pushes of the same sample change nothing. Unstamped samples (simulator) use the simple
// "ease from where we are to the new pose" interpolation.

const PLAYBACK_DELAY_MS = 300; // > one sample interval so there is always a pair to interpolate. 2026-12-14: 150 -> 300:
// in VDA 5050 mode robots send their pose at 5 Hz (visualization_hz), i.e. a new sample only every 200 ms
const MAX_EXTRAPOLATE_MS = 250; // a late sample: continue on the last velocity this long, then hold
const KEEP = 30;

interface Sample { t: number; pose: Pose } // t: performance.now() time base
interface Stamped { kind: 'stamped'; samples: Sample[]; lag: number }
interface Eased { kind: 'eased'; prev: Pose; curr: Pose; t: number; dt: number }
type Track = Stamped | Eased;

const buffers = new Map<string, Track>();

const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));
function lerp(a: Pose, b: Pose, k: number): Pose {
  return { x: a.x + (b.x - a.x) * k, y: a.y + (b.y - a.y) * k, yaw: a.yaw + wrap(b.yaw - a.yaw) * k };
}

function eased(m: Eased, now: number): Pose {
  return lerp(m.prev, m.curr, Math.min(1, Math.max(0, (now - m.t) / m.dt)));
}

/**
 * @param stampMs wall-clock time (ms since epoch) at which the robot was at `pose`, if known.
 */
export function pushPose(id: string, pose: Pose, now = performance.now(), stampMs?: number) {
  const m = buffers.get(id);
  if (stampMs != null) {
    const t = stampMs - performance.timeOrigin;
    let s = m?.kind === 'stamped' ? m : undefined;
    if (!s) {
      s = { kind: 'stamped', samples: [], lag: now - t };
      buffers.set(id, s);
    }
    const last = s.samples[s.samples.length - 1];
    if (last && t <= last.t) return; // same (or older) sample pushed again
    // Clock offset + transport delay between the robot and this browser: track the smallest seen, letting it
    // relax slowly so a one-off fast sample does not pin it forever.
    s.lag = Math.min(now - t, s.lag + 2);
    s.samples.push({ t, pose });
    if (s.samples.length > KEEP) s.samples.splice(0, s.samples.length - KEEP);
    return;
  }
  if (!m || m.kind !== 'eased') {
    buffers.set(id, { kind: 'eased', prev: pose, curr: pose, t: now, dt: 100 });
    return;
  }
  if (pose.x === m.curr.x && pose.y === m.curr.y && pose.yaw === m.curr.yaw) return;
  m.prev = eased(m, now);
  m.curr = pose;
  m.dt = Math.min(500, Math.max(30, now - m.t));
  m.t = now;
}

export function interpolatedPose(id: string, now: number): Pose | null {
  const m = buffers.get(id);
  if (!m) return null;
  if (m.kind === 'eased') return eased(m, now);
  const s = m.samples;
  if (!s.length) return null;
  const rt = now - m.lag - PLAYBACK_DELAY_MS;
  if (rt <= s[0].t) return s[0].pose;
  const last = s[s.length - 1];
  if (rt >= last.t) {
    const prev = s[s.length - 2];
    if (!prev || rt - last.t > MAX_EXTRAPOLATE_MS) return last.pose;
    const k = (rt - last.t) / Math.max(1, last.t - prev.t);
    return lerp(last.pose, { x: last.pose.x + (last.pose.x - prev.pose.x), y: last.pose.y + (last.pose.y - prev.pose.y), yaw: last.pose.yaw + wrap(last.pose.yaw - prev.pose.yaw) }, k);
  }
  for (let i = s.length - 1; i > 0; i--)
    if (s[i - 1].t <= rt) return lerp(s[i - 1].pose, s[i].pose, (rt - s[i - 1].t) / Math.max(1, s[i].t - s[i - 1].t));
  return s[0].pose;
}

export function dropPose(id: string) {
  buffers.delete(id);
}
