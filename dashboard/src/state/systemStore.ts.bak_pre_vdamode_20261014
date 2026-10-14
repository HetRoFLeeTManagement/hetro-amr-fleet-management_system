import { create } from 'zustand';

// Mirrors server/control-server.mjs: robot stacks (Fleet_Zenoh.sh) and the Open-RMF processes on the hub.

export type StageState = 'idle' | 'pending' | 'running' | 'ok' | 'fail' | 'skipped';
export type StageName = 'clock' | 'router' | 'bringup' | 'nav' | 'watchdog';

export interface RobotStack {
  stages: Record<StageName, StageState>;
  result: 'ok' | 'fail' | null;
  detail: string;
  status: { processes?: number; nav?: boolean; watchdog?: boolean; routerCloses?: number; reachable?: boolean; at: number } | null;
}

export interface FleetJob {
  id: number;
  action: 'start' | 'stop' | 'status';
  robots: string[];
  startedAt: number;
  endedAt: number | null;
  exitCode: number | null;
  log: string[];
}

export interface FmsProc {
  label: string;
  kind: 'core' | 'adapter';
  running: boolean;
  ready: boolean;
  pids: number[];
  detail: string;
  since: number | null;
}

export interface SystemSnapshot {
  robots: Record<string, RobotStack>;
  stages: StageName[];
  job: FleetJob | null;
  laptopRouter: boolean;
  fms: Record<string, FmsProc>;
  fmsBusy: boolean;
  at: number;
}

/** One robot as server/robot_telemetry.py reports it (ROS map frame, y up). */
export interface RobotTelemetry {
  online: boolean;
  lastSeenS: number | null;
  pose: { x: number; y: number; yaw: number; src: 'tf' | 'amcl_pose'; age: number | null; stamp: number | null } | null;
  /** score null + initial = AMCL has not updated since the initial pose (robot has not moved yet). */
  amcl: { x: number; y: number; yaw: number; sxy: number; syaw: number; score: number | null; initial: boolean; at: number } | null;
  odom: { v: number; vx: number; vy: number; w: number } | null;
  battery: { volts: number; soc: number; stale: boolean } | null;
  topics: Record<'odom' | 'scan' | 'amcl_pose' | 'battery', number>;
  /** Robots with a payload jack only (limo2): latest /<robot>/jack_state; null = never heard from the jack server. */
  jack?: { state: string; age: number; stale: boolean } | null;
  /** Newest Nav2 navigate_to_pose goal: short id + GoalStatus (1 accepted, 2 executing, 3 canceling, 4 succeeded, 5 canceled, 6 aborted). */
  nav?: { goal: string; status: number } | null;
}
export interface Telemetry {
  t: number;
  bridge: 'starting' | 'up' | 'down';
  robots: Record<string, RobotTelemetry>;
}

/** One task as server/fleet_bridge.py joins it from every RMF topic. Coordinates in the ROS map frame. */
export interface RmfTaskRecord {
  key: string;
  task_id: string | null;
  request_id: string | null;
  places: string[];
  requester: string | null;
  category: string;
  origin: 'operator' | 'demo' | 'external' | 'system';
  created: number;
  updated: number;
  times: Record<string, number>;
  timeline: { at: number; stage: string; text: string }[];
  bids: Record<string, { fleet: string; robot: string | null; has_proposal: boolean; cost: number | null; finish: number | null; errors: string[]; at: number }>;
  bid_window_s: number | null;
  dispatch: { status: string; fleet: string | null; robot: string | null; errors: string[] } | null;
  response: { success: boolean; errors: string[]; at: number } | null;
  state: { status: string; estimate_ms: number | null; start: number | null; finish: number | null; category: string | null; detail: string | null } | null;
  legs: { kind: 'place' | 'graph-wp'; target: string; x: number; y: number; yaw: number; status: string }[];
  waiting: string[] | null;
  assigned: { fleet: string; robot: string } | null;
  /** Where the robot's route started ("Moving the robot from [place:limo1_dock] …"). */
  start: { kind: 'place' | 'graph-wp'; target: string } | null;
}
export interface RmfRobotState {
  name: string;
  status: string;
  task_id: string;
  battery: number;
  location: { map: string; x: number; y: number; yaw: number };
  issues: unknown[];
}
export interface RmfSnapshot {
  t: number;
  fleets: Record<string, { robots: Record<string, RmfRobotState>; at: number; alive: boolean }>;
  /** ms since each fleet adapter's last heartbeat */
  heartbeat: Record<string, number>;
  /** Each robot's current itinerary in the RMF traffic schedule: the path RMF planned (ROS map frame). */
  plans?: Record<string, { plan: number; points: [number, number][]; at: number }>;
  /** Robots under the dashboard's software E-STOP (task interrupted, commission off, Nav2 cancelled). */
  estop?: Record<string, { task_id: string | null; interrupted: boolean; at: number }>;
  estop_errors?: string[];
  tasks: RmfTaskRecord[];
}

interface SystemState {
  link: 'connecting' | 'up' | 'down';
  snap: SystemSnapshot | null;
  telemetry: Telemetry | null;
  rmf: RmfSnapshot | null;
  connect(): () => void;
}

// One EventSource shared by every open view (System panel, Start/Stop fleet dialog).
let source: EventSource | null = null;
let users = 0;

export const useSystem = create<SystemState>(set => ({
  link: 'connecting',
  snap: null,
  telemetry: null,
  rmf: null,
  connect() {
    if (users++ === 0) {
      source = new EventSource('/api/system/events');
      source.addEventListener('state', e => set({ snap: JSON.parse((e as MessageEvent).data), link: 'up' }));
      source.addEventListener('telemetry', e => set({ telemetry: JSON.parse((e as MessageEvent).data), link: 'up' }));
      source.addEventListener('rmf', e => set({ rmf: JSON.parse((e as MessageEvent).data), link: 'up' }));
      source.onerror = () => set({ link: 'down', telemetry: null }); // EventSource reconnects by itself
    }
    return () => {
      if (--users === 0) {
        source?.close();
        source = null;
      }
    };
  },
}));

export interface RobotReach {
  fleet: string | null;
  ip: string | null;
  /** SSH port answers at the IP whose MAC is this robot's: powered on and on the Fleet Wi-Fi. */
  wifi: boolean;
  /** The robot's own Zenoh router has a live link to the laptop router (its stack is up). */
  zenohLinked: boolean;
}
export interface ReachReport {
  at: number;
  laptopRouter: boolean;
  robots: Record<string, RobotReach>;
}

export async function fetchReach(): Promise<ReachReport> {
  const res = await fetch('/api/amr/reach');
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.error ?? `${res.status} ${res.statusText}`);
  return data as ReachReport;
}

export async function fetchJson<T>(path: string): Promise<T> {
  const res = await fetch(`/api/${path}`);
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.error ?? `${res.status} ${res.statusText}`);
  return data as T;
}

export async function systemCall<T = unknown>(path: string, payload: object = {}): Promise<T> {
  const res = await fetch(`/api/${path}`, {
    method: 'POST',
    headers: { 'content-type': 'application/json' },
    body: JSON.stringify(payload),
  });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.error ?? `${res.status} ${res.statusText}`);
  return data as T;
}

export const jobRunning = (s: SystemSnapshot | null) => !!s?.job && !s.job.endedAt;

/** One-word health of a robot stack from the last start/status run. */
export function stackHealth(r: RobotStack): { tone: 'ok' | 'warn' | 'err' | 'idle' | 'info'; text: string } {
  const running = Object.values(r.stages).some(s => s === 'running' || s === 'pending');
  if (running) return { tone: 'info', text: 'Starting' };
  const st = r.status;
  if (st?.reachable === false) return { tone: 'err', text: 'Unreachable' };
  if (st && st.nav && st.watchdog) return { tone: 'ok', text: 'Running' };
  if (st && (st.processes ?? 0) > 0) return { tone: 'warn', text: st.nav ? 'No watchdog' : 'Nav down' };
  if (r.result === 'fail') return { tone: 'err', text: 'Failed' };
  if (st) return { tone: 'idle', text: 'Off' };
  return { tone: 'idle', text: 'Unknown' };
}
