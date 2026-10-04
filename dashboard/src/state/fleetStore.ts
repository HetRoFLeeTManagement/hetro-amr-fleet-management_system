import { create } from 'zustand';
import type { FleetSink } from '../adapters/FleetAdapter';
import { TERMINAL_TASK, type Amr, type FleetEvent, type FleetState, type SiteMap, type Task } from '../core/models';
import { dropPose, pushPose } from './motion';

const HISTORY_TTL_MS = 5 * 60_000;

interface FleetData {
  map: SiteMap | null;
  amrs: Record<string, Amr>;
  amrIds: string[];
  tasks: Record<string, Task>;
  fleet: FleetState;
}

export const useFleet = create<FleetData>(() => ({
  map: null,
  amrs: {},
  amrIds: [],
  tasks: {},
  fleet: { estop: false, demoTraffic: false, fleets: [], connection: { source: '—', status: 'connecting', detail: '' } },
}));

const eventListeners = new Set<(e: FleetEvent) => void>();
export function onFleetEvent(fn: (e: FleetEvent) => void) {
  eventListeners.add(fn);
  return () => { eventListeners.delete(fn); };
}

export const fleetSink: FleetSink = {
  setMap(map) {
    useFleet.setState({ map });
  },
  upsertAmrs(list) {
    const now = performance.now();
    useFleet.setState(s => {
      const amrs = { ...s.amrs };
      for (const a of list) {
        pushPose(a.id, a.pose, now, a.poseStamp);
        amrs[a.id] = a;
      }
      const amrIds = Object.keys(amrs).sort();
      return { amrs, amrIds: sameList(amrIds, s.amrIds) ? s.amrIds : amrIds };
    });
  },
  upsertTask(task) {
    useFleet.setState(s => {
      const cutoff = Date.now() - HISTORY_TTL_MS;
      const tasks: Record<string, Task> = {};
      for (const t of Object.values(s.tasks)) if (!(TERMINAL_TASK.has(t.status) && t.updatedAt < cutoff)) tasks[t.id] = t;
      tasks[task.id] = task;
      return { tasks };
    });
  },
  setFleet(patch) {
    useFleet.setState(s => ({ fleet: { ...s.fleet, ...patch } }));
  },
  event(e) {
    for (const fn of eventListeners) fn(e);
  },
};

export function removeAmr(id: string) {
  dropPose(id);
  useFleet.setState(s => {
    const amrs = { ...s.amrs };
    delete amrs[id];
    return { amrs, amrIds: s.amrIds.filter(x => x !== id) };
  });
}

function sameList(a: string[], b: string[]) {
  return a.length === b.length && a.every((x, i) => x === b[i]);
}
