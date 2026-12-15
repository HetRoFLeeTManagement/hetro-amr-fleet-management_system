import { rotate, unrotate, viewRotationRad } from './view';
// Shared data models. Coordinates are map metres with y pointing DOWN (screen convention);
// adapters convert from the ROS map frame (y up) by negating y and yaw.

export interface Point { x: number; y: number }
export interface Pose extends Point { yaw: number }
export interface Bounds { minX: number; minY: number; maxX: number; maxY: number }

export type NodeKind = 'waypoint' | 'patrol' | 'dock';
export interface MapNode {
  id: string;
  /** RMF waypoint name ('' for unnamed junctions). Task requests refer to places by this name. */
  name: string;
  x: number;
  y: number;
  kind: NodeKind;
  /** Robot whose charger/home this dock is. */
  robotId?: string;
  holding?: boolean;
}
/** A lane. One-way lanes run from → to; bidirectional lanes merge RMF's two opposite lanes. */
export interface MapEdge { id: string; from: string; to: string; bidirectional: boolean }

/** Occupancy grid with row 0 at the TOP of the image (y-down). Values: -1 unknown, 0 free … 100 occupied. */
export interface OccupancyGrid {
  width: number;
  height: number;
  resolution: number;
  /** World coordinate (y-down) of the image's top-left corner. */
  x0: number;
  y0: number;
  data: Int8Array;
}

export interface SiteMap {
  name: string;
  level: string;
  /** Region the camera frames by default (the nav-graph area). */
  focus: Bounds;
  /** Optional crop of the map image (dashboard frame): hides scan noise outside the building's outer walls. */
  clip?: Bounds;
  occupancy: OccupancyGrid | null;
  nodes: MapNode[];
  edges: MapEdge[];
}

export interface Battery { soc: number; voltage: number; charging: boolean }
export interface TopicSample { name: string; type: string; hz: number; value: string }

export interface PathPoint extends Point { nodeId?: string; stop?: number }
export type PathPurpose = 'task' | 'home' | 'charge' | 'manual';
export interface AmrPath { points: PathPoint[]; next: number; purpose: PathPurpose }

export interface EstopState { self: boolean; fleet: boolean }

export const AmrStatus = {
  /** Live view only: robot stack is off (no odom/scan arriving). */
  OFFLINE: 'OFFLINE',
  /** Live view only: Fleet_Zenoh.sh is bringing the stack up. */
  STARTING: 'STARTING',
  /** Live view only: stack up and the robot is driving (outside an RMF task). */
  MOVING: 'MOVING',
  IDLE: 'IDLE',
  BIDDING: 'BIDDING',
  DISPATCHED: 'DISPATCHED',
  EXECUTING: 'EXECUTING',
  COMPLETED: 'COMPLETED',
  RETURNING: 'RETURNING',
  CHARGING: 'CHARGING',
  MANUAL: 'MANUAL',
  ESTOP: 'ESTOP',
  ERROR: 'ERROR',
} as const;
export type AmrStatus = (typeof AmrStatus)[keyof typeof AmrStatus];

export interface Amr {
  id: string;
  name: string;
  fleet: string;
  model: string;
  color: string;
  homeNodeId: string;
  pose: Pose;
  /** Wall-clock time (ms) the robot was at `pose` (live robots: its TF stamp); lets the map replay real timing. */
  poseStamp?: number;
  velocity: { v: number; w: number };
  battery: Battery;
  status: AmrStatus;
  estop: EstopState;
  taskId: string | null;
  detail: string;
  path: AmrPath | null;
  topics: TopicSample[];
  /** 'manual' = a developer sent Nav2 goals directly; the robot is withdrawn from RMF bidding. */
  control: 'rmf' | 'manual';
  /** Active manual Nav2 goal (dashboard frame), if any. */
  navGoal: Pose | null;
  /** Live robot telemetry (robot topics, not RMF); absent in the simulator. */
  live?: AmrLive;
}

export interface AmrLive {
  online: boolean;
  /** Seconds since any topic of this robot arrived (null = never in this session). */
  lastSeenS: number | null;
  /** AMCL localization: 0-100 % confidence from the pose covariance, σ in m / rad. score null = still at the
   *  initial pose (AMCL updates only after the robot moves ~10 cm). */
  localization: { score: number | null; sxy: number; syaw: number } | null;
  poseSource: 'tf' | 'amcl_pose' | 'dock' | 'last';
  batteryKnown: boolean;
  /** Startup stage text while Fleet_Zenoh.sh runs, e.g. "Nav2". */
  stage: string | null;
  /** Position on the RMF nav graph: the node it is at, or the lane it is on (from → to). */
  graph: { at: string | null; from: string | null; to: string | null } | null;
}

export interface Fleet { name: string; label: string; robots: string[] }

export const TaskStatus = {
  CREATED: 'CREATED',
  QUEUED: 'QUEUED',
  ALLOCATING: 'ALLOCATING',
  BIDDING: 'BIDDING',
  AWARDED: 'AWARDED',
  DISPATCHED: 'DISPATCHED',
  EXECUTING: 'EXECUTING',
  COMPLETED: 'COMPLETED',
  CANCELLED: 'CANCELLED',
  FAILED: 'FAILED',
} as const;
export type TaskStatus = (typeof TaskStatus)[keyof typeof TaskStatus];

/** RMF auctions tasks between FLEETS; the winning fleet's adapter then picks one of its robots. */
export interface Participant { fleet: string; eligible: boolean; reason: string; available: number }
export type BidState = 'pending' | 'submitted' | 'withdrawn';
export interface Bid { fleet: string; amrId: string | null; state: BidState; cost: number | null; eta: number | null }

/** patrol = visit places; delivery = pick-up place → drop-off place with a payload (RMF "delivery"). */
export type TaskType = 'patrol' | 'delivery';

/** RMF delivery payload: what is carried. The fleet adapter's capability check decides who can bid. */
export interface DeliveryPayload { sku: string; quantity: number }

export interface Task {
  id: string;
  label: string;
  type: TaskType;
  /** operator = made in the dashboard, demo = a wms_v2.py demo task, external = another WMS client
   *  (e.g. wms_v2.py run from a terminal), system = the robot's own task (e.g. back to its charger). */
  origin: 'operator' | 'demo' | 'external' | 'system';
  nodeIds: string[];
  status: TaskStatus;
  createdAt: number;
  updatedAt: number;
  participants: Participant[];
  bids: Bid[];
  winnerFleet: string | null;
  winnerId: string | null;
  progress: { visited: number; total: number };
  paused: boolean;
  note: string;
  /** Live RMF details (absent in the simulator). */
  rmf?: TaskRmf;
}

export interface TaskTimelineEvent {
  at: number;
  /** generated · submitted · accepted · rejected · auction · bid · awarded · dispatched · robot_queued · executing · completed · failed · canceled … */
  stage: string;
  text: string;
}

export interface TaskRmf {
  taskId: string | null;
  requestId: string | null;
  requester: string | null;
  category: string;
  /** RMF place names as requested (e.g. ["3"], ["PIKACHU"]). */
  places: string[];
  timeline: TaskTimelineEvent[];
  /** Movement legs of the assigned robot, node by node. */
  legs: { target: string; nodeId: string | null; status: string }[];
  /** Robots this task is currently waiting on (traffic negotiation). */
  waiting: string[] | null;
  /** Delivery phase: to_pickup | loading | carrying | unloading | delivered | load_failed | unload_failed. */
  stage: string | null;
  estimateMs: number | null;
  /** First time each stage was reached (ms since epoch). */
  times: Record<string, number>;
  bidWindowS: number | null;
  /** Node-by-node progress of the executing robot along the route RMF planned. */
  route: { done: number; total: number; robot: string } | null;
}

export interface FleetState {
  estop: boolean;
  demoTraffic: boolean;
  fleets: Fleet[];
  connection: { source: string; status: 'connecting' | 'connected' | 'disconnected'; detail: string };
}

export type EventLevel = 'info' | 'ok' | 'warn' | 'err';
export interface FleetEvent { level: EventLevel; message: string; at: number }

export interface TaskSpec {
  type: TaskType;
  /** patrol: the places to visit. delivery: exactly [pick-up, drop-off]. */
  nodeIds: string[];
  /** delivery only: what is carried and which handler (load/unload mechanism) serves both stops. */
  payload?: DeliveryPayload;
  handler?: string;
  /** wms_v2.py-style request prefix (task1, task2 …); the live adapter builds `wms_<prefix>_<uuid8>` from it. */
  prefix?: string;
}

export const TASK_STAGES: { status: TaskStatus; label: string; short: string }[] = [
  { status: TaskStatus.CREATED, label: 'Task created', short: 'Created' },
  { status: TaskStatus.ALLOCATING, label: 'Allocation', short: 'Alloc' },
  { status: TaskStatus.BIDDING, label: 'Bidding', short: 'Bidding' },
  { status: TaskStatus.AWARDED, label: 'Bid winner', short: 'Winner' },
  { status: TaskStatus.DISPATCHED, label: 'Task dispatched', short: 'Dispatch' },
  { status: TaskStatus.EXECUTING, label: 'Task executing', short: 'Execute' },
  { status: TaskStatus.COMPLETED, label: 'Task completed', short: 'Done' },
];

export const TERMINAL_TASK: ReadonlySet<TaskStatus> = new Set([TaskStatus.COMPLETED, TaskStatus.CANCELLED, TaskStatus.FAILED]);
export const isActiveTask = (t: Task) => !TERMINAL_TASK.has(t.status);

export function stageIndex(status: TaskStatus): number {
  if (status === TaskStatus.QUEUED) return 0;
  return TASK_STAGES.findIndex(s => s.status === status);
}

export type Tone = 'ok' | 'info' | 'warn' | 'err' | 'idle';
export type DisplayStatus = AmrStatus | TaskStatus | 'PAUSED';

export const TONE: Record<DisplayStatus, Tone> = {
  OFFLINE: 'idle',
  STARTING: 'warn',
  MOVING: 'info',
  IDLE: 'ok',
  BIDDING: 'warn',
  DISPATCHED: 'info',
  EXECUTING: 'info',
  COMPLETED: 'ok',
  RETURNING: 'info',
  CHARGING: 'ok',
  MANUAL: 'warn',
  ESTOP: 'err',
  ERROR: 'err',
  CREATED: 'idle',
  QUEUED: 'warn',
  ALLOCATING: 'warn',
  AWARDED: 'ok',
  CANCELLED: 'idle',
  FAILED: 'err',
  PAUSED: 'err',
};

const LABELS: Partial<Record<DisplayStatus, string>> = {
  OFFLINE: 'Offline',
  STARTING: 'Starting',
  MOVING: 'Moving',
  IDLE: 'Idle',
  BIDDING: 'Bidding',
  DISPATCHED: 'Dispatched',
  EXECUTING: 'Executing',
  COMPLETED: 'Completed',
  RETURNING: 'Returning',
  CHARGING: 'Charging',
  MANUAL: 'Manual',
  ESTOP: 'E-Stop',
  ERROR: 'Error',
  CREATED: 'Created',
  QUEUED: 'Queued',
  ALLOCATING: 'Allocation',
  AWARDED: 'Winner',
  CANCELLED: 'Cancelled',
  FAILED: 'Failed',
  PAUSED: 'Paused',
};
export const statusLabel = (s: DisplayStatus) => LABELS[s] ?? s;

export const isStopped = (a: Amr) => a.estop.self || a.estop.fleet;
export const effectiveStatus = (a: Amr): AmrStatus => (isStopped(a) ? AmrStatus.ESTOP : a.status);

export function nextStopNode(a: Amr): string | null {
  const p = a.path;
  if (!p) return null;
  for (let i = p.next; i < p.points.length; i++) if (p.points[i].stop !== undefined) return p.points[i].nodeId ?? null;
  return null;
}

export const nodeLabel = (n: Pick<MapNode, 'name' | 'kind'>) =>
  n.kind === 'dock' ? n.name.replace(/_dock$/, ' dock') : /^\d+$/.test(n.name) ? `WP ${n.name}` : n.name || 'junction';

/** ROS map frame (y up, yaw CCW) ↔ dashboard frame (y down, then rotated by the site's view rotation, core/view.ts). */
export const toRosPose = (p: Pose): Pose => {
  const u = unrotate(p.x, p.y);
  return { x: u.x, y: -u.y, yaw: -(p.yaw - viewRotationRad()) };
};
export const fromRosPose = (p: Pose): Pose => {
  const r = rotate(p.x, -p.y);
  return { x: r.x, y: r.y, yaw: -p.yaw + viewRotationRad() };
};
