import type { Pose } from '../core/models';

interface Motion { prev: Pose; curr: Pose; t: number; dt: number }

// Pose samples arrive at the telemetry rate (~10 Hz); the map renders at display rate by
// interpolating between the last two samples, outside React.
const buffers = new Map<string, Motion>();

export function poseAt(m: Motion, now: number): Pose {
  const a = Math.min(1, Math.max(0, (now - m.t) / m.dt));
  const { prev: p, curr: c } = m;
  const dyaw = Math.atan2(Math.sin(c.yaw - p.yaw), Math.cos(c.yaw - p.yaw));
  return { x: p.x + (c.x - p.x) * a, y: p.y + (c.y - p.y) * a, yaw: p.yaw + dyaw * a };
}

export function pushPose(id: string, pose: Pose, now = performance.now()) {
  const m = buffers.get(id);
  if (!m) {
    buffers.set(id, { prev: pose, curr: pose, t: now, dt: 100 });
    return;
  }
  m.prev = poseAt(m, now);
  m.curr = pose;
  m.dt = Math.min(500, Math.max(30, now - m.t));
  m.t = now;
}

export function interpolatedPose(id: string, now: number): Pose | null {
  const m = buffers.get(id);
  return m ? poseAt(m, now) : null;
}

export function dropPose(id: string) {
  buffers.delete(id);
}
