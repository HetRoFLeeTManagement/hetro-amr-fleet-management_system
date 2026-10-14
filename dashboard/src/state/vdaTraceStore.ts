import { create } from 'zustand';

/** One sampled conversion from the laptop's VDA 5050 bridge (topic /vda5050/trace, see its trace.py).
 *  dir 'in'  = AMR → laptop: a VDA 5050 JSON message (MQTT) and the ROS messages the listener made of it.
 *  dir 'out' = laptop → AMR: the ROS input (RMF goal, initial pose, jack call, heartbeat) and the JSON sent. */
export interface VdaTraceRec {
  dir: 'in' | 'out';
  t: number; // unix seconds
  robot: string | null;
  key: string; // "<robot>/<kind>", e.g. "limo1/visualization", "fleet/heartbeat/limo1_fleet"
  mqtt: { topic: string; json: unknown };
  ros: { topic: string; type: string; msg: unknown }[];
}

export interface VdaTraceCell {
  rec: VdaTraceRec;
  count: number;
}

/** Slot of the fixed table a sample belongs to: "<robot or fleet:NAME>|<dir>|<row id>" (row ids = /api/vda/mapping). */
export const slot = (who: string, dir: 'in' | 'out', row: string) => `${who}|${dir}|${row}`;

function slotsOf(rec: VdaTraceRec): string[] {
  const kind = rec.key.split('/').slice(1).join('/');
  const r = rec.robot ?? '';
  if (rec.dir === 'in') {
    if (kind === 'connection') return [slot(r, 'in', 'connection')];
    const topics = rec.ros.map(e => e.topic);
    const out: string[] = [];
    if (topics.some(t => t === '/tf' || t.endsWith('/tf'))) out.push(slot(r, 'in', 'tf'));
    if (topics.some(t => t.endsWith('/amcl_pose'))) out.push(slot(r, 'in', 'amcl'));
    if (topics.some(t => t.endsWith('/odom'))) out.push(slot(r, 'in', 'odom'));
    if (topics.some(t => t.endsWith('jack_state'))) out.push(slot(r, 'in', 'jack'));
    if (topics.some(t => /status|battery/.test(t))) out.push(slot(r, 'in', 'battery'));
    if (kind === 'state') out.push(slot(r, 'in', 'result'));
    return out;
  }
  if (kind.startsWith('heartbeat/')) return [slot(`fleet:${kind.slice('heartbeat/'.length)}`, 'out', 'heartbeat')];
  if (kind === 'order') {
    const cause = rec.ros[0]?.topic ?? '';
    return [slot(r, 'out', /jack_(up|down)/.test(cause) ? 'jack' : 'nav')];
  }
  if (kind === 'instantActions') {
    const actions = (rec.mqtt.json as { actions?: { actionType?: string }[] })?.actions ?? [];
    return [slot(r, 'out', actions[0]?.actionType ?? 'instantActions')];
  }
  return [slot(r, rec.dir, kind)];
}

interface VdaTraceState {
  cells: Record<string, VdaTraceCell>;
  paused: boolean;
  add(rec: VdaTraceRec): void;
  clear(): void;
  setPaused(p: boolean): void;
}

export const useVdaTrace = create<VdaTraceState>((set, get) => ({
  cells: {},
  paused: false,
  add(rec) {
    if (get().paused || !rec?.key) return;
    set(s => {
      const cells = { ...s.cells };
      for (const k of slotsOf(rec)) cells[k] = { rec, count: (cells[k]?.count ?? 0) + 1 };
      return { cells };
    });
  },
  clear: () => set({ cells: {} }),
  setPaused: paused => set({ paused }),
}));
