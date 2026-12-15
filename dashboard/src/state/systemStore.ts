import { create } from 'zustand';
import { useVdaTrace } from './vdaTraceStore';

// Mirrors server/control-server.mjs: robot stacks (Fleet_Zenoh.sh or Fleet_VDA.sh) and the Open-RMF processes on the hub.

export type StageState = 'idle' | 'pending' | 'running' | 'ok' | 'fail' | 'skipped';
/** router = Zenoh mode only (robot_zenoh.sh), vda = VDA 5050 mode only (robot_vda.sh, the robot's MQTT node). */
export type StageName = 'clock' | 'router' | 'bringup' | 'nav' | 'watchdog' | 'vda';
/** How the laptop talks to the robots: rmw_zenoh, or VDA 5050 JSON over MQTT (ROS stays on each machine). */
export type CommMode = 'zenoh' | 'zenoh-select' | 'vda';

/** VDA 5050 mode: broker → laptop MQTT clients (talker: commands, listener: robot data). */
export interface VdaLink {
  broker: boolean;
  talker: { running: boolean; mqtt: 'connected' | 'lost' | null; since: number | null };
  listener: { running: boolean; mqtt: 'connected' | 'lost' | null; since: number | null };
  starting: boolean;
  log: string;
  /** started outside the dashboard (e.g. rmf_vda.sh) */
  external: boolean;
}

export interface RobotStack {
  stages: Record<StageName, StageState>;
  result: 'ok' | 'fail' | null;
  detail: string;
  status: { processes?: number; nav?: boolean; watchdog?: boolean; vda?: boolean; routerCloses?: number; reachable?: boolean; at: number } | null;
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
  /** null until the operator picked a mode (top left). */
  mode: CommMode | null;
  modeSwitch: { from: CommMode | null; to: CommMode; step: string; at: number } | null;
  modeError: { to: CommMode; message: string; at: number } | null;
  /** Why the mode cannot be switched right now (robots not on their docks, tasks running, …). */
  modeBlockers: string[];
  /** 2026-12-13 temporary: which map/nav graph the launcher and the RMF adapters use (Map 2 = momap, limo1 only). */
  site?: 'map1' | 'map2';
  /** about where the robots are - shown in the switch dialog; the operator confirms the AMRs are parked */
  modeWarnings?: string[];
  vda: VdaLink | null;
  /** VDA mode: shared robots started step by step and stopped with `stop-own` (only the dashboard's own processes). */
  stepRobots?: string[];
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
  /** VDA 5050 mode: this robot's MQTT link as the laptop's listener sees it. */
  vda?: { online: boolean; connection: string | null; lastHeardS: number | null; lost: number | null; errors: string[]; orderId: string | null; driving: boolean | null };
}
export interface Telemetry {
  t: number;
  bridge: 'starting' | 'up' | 'down';
  robots: Record<string, RobotTelemetry>;
  /** VDA 5050 mode: seconds since the listener's last /vda5050/robot_states (null = never). */
  vdaListenerS?: number | null;
}

/** One task as server/fleet_bridge.py joins it from every RMF topic. Coordinates in the ROS map frame. */
export interface RmfTaskRecord {
  key: string;
  /** why the bridge closed it as lost (dispatcher or fleet adapter restarted) */
  lost_reason?: string;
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
  /** Delivery phase (fleet_bridge.py delivery_stage), null for patrols. */
  stage?: string | null;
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
// 2026-12-13: after a control-server restart the page kept a dead stream (through the Vite proxy no error fires, so
// EventSource never reconnects) and showed stale data until a reload. Telemetry normally arrives at 10 Hz: silence for
// STREAM_STALE_MS means the stream is dead -> open a new one.
const STREAM_STALE_MS = 8000;
let lastEvent = 0;
let watchdog: ReturnType<typeof setInterval> | undefined;

export const useSystem = create<SystemState>(set => ({
  link: 'connecting',
  snap: null,
  telemetry: null,
  rmf: null,
  connect() {
    const open = () => {
      source?.close();
      lastEvent = Date.now();
      source = new EventSource('/api/system/events');
      const seen = () => (lastEvent = Date.now());
      source.addEventListener('state', e => (seen(), set({ snap: JSON.parse((e as MessageEvent).data), link: 'up' })));
      source.addEventListener('telemetry', e => (seen(), set({ telemetry: JSON.parse((e as MessageEvent).data), link: 'up' })));
      source.addEventListener('rmf', e => (seen(), set({ rmf: JSON.parse((e as MessageEvent).data), link: 'up' })));
      // VDA 5050 developer view: live JSON <-> ROS conversion samples (only sent while that view is open)
      source.addEventListener('vdatrace', e => useVdaTrace.getState().add(JSON.parse((e as MessageEvent).data)));
      source.onerror = () => set({ link: 'down', telemetry: null }); // EventSource reconnects by itself
    };
    if (users++ === 0) {
      open();
      watchdog = setInterval(() => {
        if (Date.now() - lastEvent > STREAM_STALE_MS) {
          set({ link: 'down', telemetry: null });
          open();
        }
      }, 2000);
    }
    return () => {
      if (--users === 0) {
        clearInterval(watchdog);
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
  /** Zenoh mode: the robot's own router is linked to the laptop router. VDA mode: the robot's VDA 5050 node
   *  has a TCP connection to the laptop MQTT broker. (Either way: its stack is up.) */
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
  if (st && st.nav && st.watchdog && st.vda !== false) return { tone: 'ok', text: 'Running' };
  if (st && st.nav && st.watchdog) return { tone: 'warn', text: 'No VDA node' };
  if (st && (st.processes ?? 0) > 0) return { tone: 'warn', text: st.nav ? 'No watchdog' : 'Nav down' };
  if (r.result === 'fail') return { tone: 'err', text: 'Failed' };
  if (st) return { tone: 'idle', text: 'Off' };
  return { tone: 'idle', text: 'Unknown' };
}
