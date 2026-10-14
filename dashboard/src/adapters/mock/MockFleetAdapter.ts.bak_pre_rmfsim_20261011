import { load as loadYaml } from 'js-yaml';
import type { FleetAdapter, FleetSink } from '../FleetAdapter';
import { buildGraph, polylineLength, shortestPath, type Graph } from '../../core/graph';
import { buildSite, occupancyAt, occupancyFromPgm, type MapYaml, type RmfNavGraph } from '../../core/site';
import {
  AmrStatus as S,
  TaskStatus as T,
  TERMINAL_TASK,
  nodeLabel,
  toRosPose,
  type Amr,
  type AmrStatus,
  type Bid,
  type EventLevel,
  type Fleet,
  type PathPoint,
  type PathPurpose,
  type Point,
  type Pose,
  type SiteMap,
  type Task,
  type TaskSpec,
  type TopicSample,
} from '../../core/models';

const TICK = 0.1;
const MIN_BATTERY = 30;
const CHARGED = 95;
const DWELL = 1.5;

/** Site manifest; lists the map and nav graph files in the same folder. See public/site/README.md. */
const SITE_DIR = '/site/';

export const FLEETS: Fleet[] = [
  // 2026-10-07: one RMF fleet per Limo (limo2 has the screw jack and is the only delivery fleet)
  { name: 'limo1_fleet', label: 'Limo 1', robots: ['limo1'] },
  { name: 'limo2_fleet', label: 'Limo 2 · jack', robots: ['limo2'] },
  { name: 'hiwonder_fleet', label: 'Hiwonder', robots: ['hiwonder1', 'hiwonder2'] },
  { name: 'turtlebot_fleet', label: 'TurtleBot', robots: ['turtlebot1'] },
];

export interface RobotSpec {
  id: string;
  fleet: string;
  model: string;
  color: string;
  soc: number;
  vMax: number;
  wMax: number;
  dockYawDeg: number;
  /** `charger` waypoint from the robot's fleet config. */
  charger: string;
  holonomic?: boolean;
  battery: { topic: string; type: string; vEmpty: number; vFull: number; milli?: boolean };
  baseFrame: string;
}

// Values from FLEET_README.md and the fleet configs (speeds = RMF limits, docks = map yaw).
export const ROBOTS: RobotSpec[] = [
  { id: 'limo1', fleet: 'limo1_fleet', model: 'AgileX Limo Pro', color: '#0d9488', soc: 84, vMax: 0.25, wMax: 0.8, dockYawDeg: 180, charger: 'limo1_dock',
    battery: { topic: '/limo1/status', type: 'limo_msgs/LimoStatus', vEmpty: 9.9, vFull: 12.6 }, baseFrame: 'limo1_base_link' },
  { id: 'limo2', fleet: 'limo2_fleet', model: 'AgileX Limo Pro', color: '#0284c7', soc: 71, vMax: 0.25, wMax: 0.8, dockYawDeg: 180, charger: 'limo2_dock',
    battery: { topic: '/limo2_status', type: 'limo_msgs/LimoStatus', vEmpty: 9.9, vFull: 12.6 }, baseFrame: 'limo2_base_footprint' },
  { id: 'hiwonder1', fleet: 'hiwonder_fleet', model: 'Hiwonder MentorPi', color: '#7c3aed', soc: 79, vMax: 0.25, wMax: 0.8, dockYawDeg: 180, charger: 'hiwonder1_dock',
    battery: { topic: '/hiwonder1/battery_status', type: 'std_msgs/UInt16', vEmpty: 6.9, vFull: 8.4, milli: true }, baseFrame: 'hiwonder1_base_footprint' },
  { id: 'hiwonder2', fleet: 'hiwonder_fleet', model: 'MentorPi Mecanum', color: '#db2777', soc: 33, vMax: 0.25, wMax: 0, dockYawDeg: -90, holonomic: true, charger: 'hiwonder2_dock',
    battery: { topic: '/hiwonder2/battery_status', type: 'std_msgs/UInt16', vEmpty: 6.9, vFull: 8.4, milli: true }, baseFrame: 'hiwonder2_base_footprint' },
  { id: 'turtlebot1', fleet: 'turtlebot_fleet', model: 'TurtleBot3 Burger', color: '#d97706', soc: 92, vMax: 0.22, wMax: 1.0, dockYawDeg: 180, charger: 'turtlebot_dock',
    battery: { topic: '/turtlebot1/battery_state', type: 'sensor_msgs/BatteryState', vEmpty: 11.0, vFull: 12.6 }, baseFrame: 'turtlebot1_base_footprint' },
];

interface Route { points: PathPoint[]; next: number; purpose: PathPurpose; hard: boolean[] }

interface SimRobot {
  spec: RobotSpec;
  id: string;
  dockId: string;
  x: number;
  y: number;
  yaw: number;
  v: number;
  w: number;
  soc: number;
  status: AmrStatus;
  estop: boolean;
  taskId: string | null;
  route: Route | null;
  edge: [string, string] | null;
  dwell: number;
  statusUntil: number;
  detail: string;
  manual: boolean;
  navGoal: Pose | null;
  rotateTo: number | null;
}

interface SimBid extends Bid { revealAt: number }
interface SimTask extends Omit<Task, 'bids'> { bids: SimBid[]; phaseAt: number }

function mulberry32(seed: number) {
  let a = seed;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));
const dist = (a: Point, b: Point) => Math.hypot(a.x - b.x, a.y - b.y);
const ACCEL = 0.4;

/** The site shipped in public/site/: map image + RMF nav graph, docks assigned to their robots. */
export async function loadSite(): Promise<SiteMap> {
  const get = async (file: string) => {
    const res = await fetch(SITE_DIR + file);
    if (!res.ok) throw new Error(`${SITE_DIR}${file}: HTTP ${res.status}`);
    return res;
  };
  const manifest = (await (await get('site.json')).json()) as { name: string; graph: string; map: string };
  const [graphText, metaText] = await Promise.all([get(manifest.graph).then(r => r.text()), get(manifest.map).then(r => r.text())]);
  const meta = loadYaml(metaText) as MapYaml & { image: string };
  const image = await get(meta.image).then(r => r.arrayBuffer());
  const graph = loadYaml(graphText) as RmfNavGraph;
  return buildSite(manifest.name, graph, Object.fromEntries(ROBOTS.map(r => [r.id, r.charger])), occupancyFromPgm(image, meta));
}

/**
 * Deterministic in-browser simulation of the CAAR Lab fleet on the real map and nav graph.
 * Same seed + same operator actions → same run. `speed` scales robot motion only; the task
 * pipeline (allocation, bidding) runs in real time so its states stay readable.
 */
export class MockFleetAdapter implements FleetAdapter {
  readonly capabilities = { demoTraffic: true, devTools: true };

  private sink!: FleetSink;
  private site!: SiteMap;
  private graph!: Graph;
  private robots: SimRobot[] = [];
  private tasks = new Map<string, SimTask>();
  private timers: { at: number; fn: () => void }[] = [];
  private interval: ReturnType<typeof setInterval> | undefined;
  private time = 0;
  private nextTaskNo = 101;
  private fleetEstop = false;
  private nextDemoAt = 14;
  private disposed = false;
  private readonly rng: () => number;
  private readonly noise: () => number;
  private demoTraffic: boolean;
  private readonly seed: number;
  private readonly speed: number;

  constructor({ seed = 42, demoTraffic = true, speed = 2 }: { seed?: number; demoTraffic?: boolean; speed?: number } = {}) {
    this.seed = seed;
    this.speed = speed;
    this.rng = mulberry32(seed);
    this.noise = mulberry32(seed ^ 0x5bd1e995);
    this.demoTraffic = demoTraffic;
  }

  connect(sink: FleetSink) {
    this.sink = sink;
    this.disposed = false;
    sink.setFleet({
      fleets: FLEETS,
      demoTraffic: this.demoTraffic,
      connection: { source: 'mock', status: 'connecting', detail: 'Loading site…' },
    });
    this.loadSite()
      .then(site => {
        if (!this.disposed) this.start(site);
      })
      .catch(err => {
        sink.setFleet({ connection: { source: 'mock', status: 'disconnected', detail: 'Site failed to load' } });
        this.emit('err', `Could not load the site: ${err instanceof Error ? err.message : String(err)}`);
      });
  }

  disconnect() {
    this.disposed = true;
    clearInterval(this.interval);
    this.sink?.setFleet({ connection: { source: 'mock', status: 'disconnected', detail: 'Simulator stopped' } });
  }

  private loadSite(): Promise<SiteMap> {
    return loadSite();
  }

  private start(site: SiteMap) {
    this.site = site;
    this.graph = buildGraph(site);
    this.robots = [];
    for (const spec of ROBOTS) {
      const dock = site.nodes.find(n => n.robotId === spec.id);
      if (!dock) {
        this.emit('err', `${spec.id}: charger '${spec.charger}' is not in the nav graph — robot skipped`);
        continue;
      }
      this.robots.push({
        spec, id: spec.id, dockId: dock.id, x: dock.x, y: dock.y, yaw: wrap((-spec.dockYawDeg * Math.PI) / 180),
        v: 0, w: 0, soc: spec.soc, status: S.CHARGING, estop: false, taskId: null, route: null, edge: null,
        dwell: 0, statusUntil: 0, detail: `Docked at ${nodeLabel(dock)}`, manual: false, navGoal: null, rotateTo: null,
      });
    }
    this.sink.setMap(site);
    this.sink.setFleet({
      estop: false,
      connection: { source: 'mock', status: 'connected', detail: `Simulator · ${this.speed}× · seed ${this.seed}` },
    });
    this.publishAmrs();
    const id = (name: string) => site.nodes.find(n => n.name === name)?.id;
    const first = ['3', '12'].map(id).filter(Boolean) as string[];
    const second = ['PIKACHU'].map(id).filter(Boolean) as string[];
    if (first.length) this.after(1.5, () => this.submitTask({ type: 'patrol', nodeIds: first }, 'demo'));
    if (second.length) this.after(6, () => this.submitTask({ type: 'patrol', nodeIds: second }, 'demo'));
    this.interval = setInterval(() => this.tick(), TICK * 1000);
  }

  // ── Commands ────────────────────────────────────────────────────────────

  submitTasks(specs: TaskSpec[], origin: 'operator' | 'demo'): Promise<string[]> {
    return Promise.resolve(specs.map(spec => this.submitTask(spec, origin)));
  }

  submitTask(spec: TaskSpec, origin: Task['origin'] = 'operator'): string {
    if (!this.graph) throw new Error('Site not loaded yet');
    const ids = spec.nodeIds.filter(id => this.graph.nodes.has(id));
    if (!ids.length) throw new Error('A task needs at least one valid waypoint');
    const no = this.nextTaskNo++;
    const now = Date.now();
    const t: SimTask = {
      id: `task_${no}`, label: `#${no}`, type: spec.type, origin, nodeIds: ids, status: T.CREATED,
      createdAt: now, updatedAt: now, participants: [], bids: [], winnerFleet: null, winnerId: null,
      progress: { visited: 0, total: ids.length }, paused: false, note: 'Awaiting allocation', phaseAt: this.time + 0.8,
    };
    this.tasks.set(t.id, t);
    this.touch(t);
    this.emit('info', `Task ${t.label} created · ${ids.map(n => this.nodeName(n)).join(' → ')}`);
    return t.id;
  }

  estop(amrId: string) {
    const r = this.robot(amrId);
    if (!r || r.estop) return;
    r.estop = true;
    r.v = 0;
    r.w = 0;
    this.syncPause();
    this.emit('err', `${r.id} E-STOP engaged`);
    this.publishAmrs();
  }

  releaseEstop(amrId: string) {
    const r = this.robot(amrId);
    if (!r || !r.estop) return;
    r.estop = false;
    this.syncPause();
    this.emit('info', `${r.id} E-STOP released${this.fleetEstop ? ' · global E-STOP still active' : ''}`);
    this.publishAmrs();
  }

  estopAll() {
    if (this.fleetEstop) return;
    this.fleetEstop = true;
    for (const r of this.robots) { r.v = 0; r.w = 0; }
    for (const t of this.tasks.values()) {
      if (t.status === T.CREATED || t.status === T.ALLOCATING || t.status === T.BIDDING) this.queue(t, 'Fleet E-STOP active');
    }
    this.syncPause();
    this.releaseBidders();
    this.sink.setFleet({ estop: true });
    this.emit('err', 'Global E-STOP — all robots stopped');
    this.publishAmrs();
  }

  releaseAll() {
    if (!this.fleetEstop) return;
    this.fleetEstop = false;
    this.syncPause();
    this.sink.setFleet({ estop: false });
    this.emit('info', 'Global E-STOP released');
    this.publishAmrs();
  }

  cancelAllTasks(reason = 'Cancelled by operator') {
    let n = 0;
    for (const t of this.tasks.values()) {
      if (TERMINAL_TASK.has(t.status)) continue;
      t.status = T.CANCELLED;
      t.note = reason;
      t.paused = false;
      n++;
      this.touch(t);
    }
    for (const r of this.robots) {
      if (!r.taskId) continue;
      r.taskId = null;
      r.route = null;
      r.v = 0;
      r.w = 0;
      r.dwell = 0;
      r.statusUntil = this.time + 2;
      this.setStatus(r, S.IDLE, 'Task cancelled');
    }
    this.releaseBidders();
    if (n) this.emit('warn', `${n} task${n === 1 ? '' : 's'} cancelled`);
    this.publishAmrs();
  }

  sendAllHome() {
    this.cancelAllTasks('Preempted · fleet sent to docks');
    this.setDemoTraffic(false);
    const skipped: string[] = [];
    for (const r of this.robots) {
      if (this.stopped(r)) { skipped.push(r.id); continue; }
      r.manual = false;
      r.navGoal = null;
      r.rotateTo = null;
      if (!this.goDock(r, 'home')) skipped.push(r.id);
    }
    this.emit('info', `Fleet returning to docks${skipped.length ? ` · not moving: ${skipped.join(', ')}` : ''}`);
    this.publishAmrs();
  }

  setDemoTraffic(on: boolean) {
    if (this.demoTraffic === on) return;
    this.demoTraffic = on;
    if (on) this.nextDemoAt = this.time + 3;
    this.sink.setFleet({ demoTraffic: on });
  }

  // ── Developer overrides (RViz-style) ────────────────────────────────────

  sendNavGoal(amrId: string, pose: Pose) {
    const r = this.robot(amrId);
    if (!r) return;
    const ros = toRosPose(pose);
    this.emit('info', `Published /${r.id}/goal_pose · x ${ros.x.toFixed(2)}  y ${ros.y.toFixed(2)}  θ ${this.deg(ros.yaw)}°`);
    if (!this.isFree(pose)) {
      this.emit('err', `${r.id}: Nav2 rejected the goal — target is in an occupied or unknown map cell`);
      return;
    }
    if (r.taskId) {
      const t = this.tasks.get(r.taskId);
      if (t) {
        t.status = T.CANCELLED;
        t.note = 'Preempted · manual override';
        this.touch(t);
        this.emit('warn', `Task ${t.label} preempted by manual override on ${r.id}`);
      }
      r.taskId = null;
    }
    r.manual = true;
    r.navGoal = pose;
    r.rotateTo = null;
    this.setRoute(r, this.planToPose(r, pose), 'manual');
    this.setStatus(r, S.MANUAL, 'Manual · driving to Nav2 goal');
    this.releaseBidders();
    this.publishAmrs();
  }

  cancelNavGoal(amrId: string) {
    const r = this.robot(amrId);
    if (!r || !r.manual) return;
    r.route = null;
    r.navGoal = null;
    r.rotateTo = null;
    r.v = 0;
    r.w = 0;
    this.setStatus(r, S.MANUAL, 'Manual · goal cancelled');
    this.emit('info', `Cancelled the active goal on /${r.id}/navigate_to_pose`);
    this.publishAmrs();
  }

  setInitialPose(amrId: string, pose: Pose) {
    const r = this.robot(amrId);
    if (!r) return;
    const ros = toRosPose(pose);
    this.emit('info', `Published /${r.id}/initialpose · x ${ros.x.toFixed(2)}  y ${ros.y.toFixed(2)}  θ ${this.deg(ros.yaw)}°`);
    r.x = pose.x;
    r.y = pose.y;
    r.yaw = pose.yaw;
    r.v = 0;
    r.w = 0;
    r.edge = null;
    r.rotateTo = null;
    if (!r.route) {
      this.publishAmrs();
      return;
    }
    // AMCL jumped: whatever the robot was doing is re-planned from the new estimate.
    const purpose = r.route.purpose;
    if (purpose === 'manual' && r.navGoal) this.setRoute(r, this.planToPose(r, r.navGoal), 'manual');
    else if (purpose === 'task' && r.taskId) {
      const t = this.tasks.get(r.taskId)!;
      const plan = this.planTask(r, t.nodeIds.slice(t.progress.visited));
      if (plan) {
        for (const p of plan.points) if (p.stop !== undefined) p.stop += t.progress.visited;
        this.setRoute(r, plan.points, 'task');
      }
    } else if (purpose === 'home' || purpose === 'charge') {
      r.route = null;
      this.goDock(r, purpose);
    }
    this.publishAmrs();
  }

  releaseManual(amrId: string) {
    const r = this.robot(amrId);
    if (!r || !r.manual) return;
    r.manual = false;
    r.navGoal = null;
    r.route = null;
    r.rotateTo = null;
    r.v = 0;
    r.statusUntil = this.time;
    this.setStatus(r, S.IDLE, 'Back under RMF control');
    this.emit('ok', `${r.id} returned to RMF control`);
    this.publishAmrs();
  }

  /** Nav2 plans in free space; approximated as: lanes to the waypoint nearest the goal, then straight in. */
  private planToPose(r: SimRobot, pose: Pose): PathPoint[] {
    if (dist(r, pose) < 1.2) return [{ x: r.x, y: r.y }, { x: pose.x, y: pose.y }];
    const plan = this.planFrom(r, this.nearestNodeId(pose));
    const pts = plan ? plan.points : [{ x: r.x, y: r.y }];
    return [...pts, { x: pose.x, y: pose.y }];
  }

  private isFree(p: Point) {
    const g = this.site.occupancy;
    return !g || occupancyAt(g, p.x, p.y) === 0;
  }

  private deg = (rad: number) => Math.round((rad * 180) / Math.PI);

  // ── Simulation loop ─────────────────────────────────────────────────────

  private tick() {
    this.time += TICK;
    const due = this.timers.filter(t => t.at <= this.time);
    this.timers = this.timers.filter(t => t.at > this.time);
    due.forEach(t => t.fn());
    for (const r of this.robots) this.stepRobot(r);
    for (const t of this.tasks.values()) this.stepTask(t);
    for (const [id, t] of this.tasks) if (TERMINAL_TASK.has(t.status) && Date.now() - t.updatedAt > 60_000) this.tasks.delete(id);
    this.stepDemo();
    this.publishAmrs();
  }

  private stepRobot(r: SimRobot) {
    const dt = TICK * this.speed;
    if (r.status === S.COMPLETED && this.time >= r.statusUntil) {
      if (!this.goDock(r, 'charge')) this.setStatus(r, S.IDLE, 'Awaiting task');
    }
    if (r.status === S.CHARGING) {
      r.soc = Math.min(100, r.soc + 0.25 * dt);
      if (r.soc >= CHARGED) this.setStatus(r, S.IDLE, `Charged · at ${this.nodeName(r.dockId)}`);
    }
    this.move(r, dt);
    if (r.status !== S.CHARGING) r.soc = Math.max(0, r.soc - (Math.abs(r.v) > 0.02 ? 0.06 : 0.004) * dt);
    if (r.status === S.IDLE && !this.stopped(r) && !r.route && this.time >= r.statusUntil) {
      if (this.atDock(r)) {
        if (r.soc < CHARGED) this.setStatus(r, S.CHARGING, `Docked at ${this.nodeName(r.dockId)}`);
      } else if (this.goDock(r, 'charge') && r.soc < MIN_BATTERY) {
        this.emit('warn', `${r.id} battery ${Math.round(r.soc)}% — returning to dock`);
      }
    }
  }

  private move(r: SimRobot, dt: number) {
    const route = r.route;
    if (!route && r.rotateTo !== null && !this.stopped(r)) {
      const err = wrap(r.rotateTo - r.yaw);
      const turn = clamp(err, -r.spec.wMax * dt, r.spec.wMax * dt);
      r.yaw = wrap(r.yaw + turn);
      r.w = turn / dt;
      if (Math.abs(err) < 0.02) { r.rotateTo = null; r.w = 0; }
      return;
    }
    if (!route || this.stopped(r) || r.status === S.CHARGING) { r.v = 0; r.w = 0; return; }
    if (r.dwell > 0) { r.dwell -= dt; r.v = 0; r.w = 0; return; }
    const target = route.points[route.next];
    const d = dist(r, target);
    if (d < 0.02) { this.arrive(r); return; }
    const heading = Math.atan2(target.y - r.y, target.x - r.x);
    let align = 1;
    if (!r.spec.holonomic) {
      const err = wrap(heading - r.yaw);
      const turn = clamp(err, -r.spec.wMax * dt, r.spec.wMax * dt);
      r.yaw = wrap(r.yaw + turn);
      r.w = turn / dt;
      align = Math.abs(err) < 0.45 ? Math.cos(err) : 0;
    }
    let dStop = d;
    for (let i = route.next; i < route.points.length - 1 && !route.hard[i]; i++) dStop += dist(route.points[i], route.points[i + 1]);
    const vTarget = align * clamp(Math.sqrt(2 * ACCEL * dStop), 0.05, r.spec.vMax);
    r.v = r.v < vTarget ? Math.min(vTarget, r.v + ACCEL * dt) : Math.max(vTarget, r.v - 2 * ACCEL * dt);
    const step = Math.min(r.v * dt, d);
    r.x += ((target.x - r.x) / d) * step;
    r.y += ((target.y - r.y) / d) * step;
  }

  private arrive(r: SimRobot) {
    const route = r.route!;
    const p = route.points[route.next];
    r.x = p.x;
    r.y = p.y;
    route.next++;
    const nxt = route.points[route.next];
    r.edge = p.nodeId && nxt?.nodeId ? [p.nodeId, nxt.nodeId] : null;
    if (p.stop !== undefined && r.taskId) {
      const t = this.tasks.get(r.taskId);
      if (t) {
        t.progress.visited = p.stop + 1;
        r.dwell = DWELL;
        this.touch(t);
      }
    }
    if (route.next >= route.points.length) this.finishRoute(r);
  }

  private finishRoute(r: SimRobot) {
    const purpose = r.route!.purpose;
    r.route = null;
    r.edge = null;
    r.v = 0;
    r.w = 0;
    r.dwell = 0;
    if (purpose === 'task') {
      const t = r.taskId ? this.tasks.get(r.taskId) : undefined;
      r.taskId = null;
      if (t) {
        t.status = T.COMPLETED;
        t.note = `Completed by ${r.id}`;
        this.touch(t);
        this.emit('ok', `Task ${t.label} completed by ${r.id}`);
      }
      this.setStatus(r, S.COMPLETED, t ? `Finished ${t.label}` : 'Finished');
      r.statusUntil = this.time + 2.5;
    } else if (purpose === 'manual') {
      r.rotateTo = r.spec.holonomic || !r.navGoal ? null : r.navGoal.yaw;
      r.navGoal = null;
      this.setStatus(r, S.MANUAL, 'Manual · goal reached');
      this.emit('ok', `${r.id} reached its manual Nav2 goal`);
    } else {
      r.yaw = wrap((-r.spec.dockYawDeg * Math.PI) / 180);
      this.setStatus(r, S.CHARGING, `Docked at ${this.nodeName(r.dockId)}`);
    }
  }

  /** RMF finishing request "charge": an idle robot returns to its own dock. */
  private goDock(r: SimRobot, purpose: PathPurpose): boolean {
    if (this.atDock(r)) {
      r.route = null;
      this.setStatus(r, S.CHARGING, `Docked at ${this.nodeName(r.dockId)}`);
      return true;
    }
    const plan = this.planFrom(r, r.dockId);
    if (!plan) return false;
    this.setRoute(r, plan.points, purpose);
    this.setStatus(r, S.RETURNING, `Returning → ${this.nodeName(r.dockId)}`);
    return true;
  }

  private atDock(r: SimRobot) {
    const dock = this.graph.nodes.get(r.dockId)!;
    return dist(r, dock) < 0.05 && !r.route;
  }

  // ── Task pipeline (fleet-level auction, as in rmf_task_dispatcher) ──────

  private stepTask(t: SimTask) {
    if (TERMINAL_TASK.has(t.status)) return;
    switch (t.status) {
      case T.CREATED:
      case T.QUEUED:
        if (this.time >= t.phaseAt) this.allocate(t);
        break;
      case T.ALLOCATING:
        if (this.time >= t.phaseAt) this.openBidding(t);
        break;
      case T.BIDDING:
        this.collectBids(t);
        if (this.time >= t.phaseAt) this.award(t);
        break;
      case T.AWARDED:
        if (this.time >= t.phaseAt) this.dispatch(t);
        break;
      case T.DISPATCHED:
        if (this.time >= t.phaseAt) this.beginExecution(t);
        break;
    }
  }

  /** Why a robot cannot take a new task, or '' if it can. Finishing tasks (return/charge) are preemptible. */
  private unavailable(r: SimRobot): string {
    if (this.stopped(r)) return 'E-STOP';
    if (r.manual) return 'manual override';
    if (r.taskId) return `busy with ${this.tasks.get(r.taskId)?.label ?? 'a task'}`;
    if (r.status === S.ERROR) return 'fault';
    if (r.soc < MIN_BATTERY) return `battery ${Math.round(r.soc)}%`;
    return '';
  }

  private fleetCandidates(fleet: string) {
    return this.robots.filter(r => r.spec.fleet === fleet && !this.unavailable(r));
  }

  private allocate(t: SimTask) {
    if (this.fleetEstop) return this.queue(t, 'Fleet E-STOP active');
    t.participants = FLEETS.map(f => {
      const robots = this.robots.filter(r => r.spec.fleet === f.name);
      const available = robots.filter(r => !this.unavailable(r)).length;
      const reason = available
        ? `${available} robot${available === 1 ? '' : 's'} available`
        : robots.length ? robots.map(r => `${r.id} ${this.unavailable(r)}`).join(', ') : 'no robots registered';
      return { fleet: f.name, eligible: available > 0, reason, available };
    });
    if (!t.participants.some(p => p.eligible)) return this.queue(t, 'No robot available in any fleet');
    t.status = T.ALLOCATING;
    t.note = '';
    t.phaseAt = this.time + 1.4;
    for (const p of t.participants) {
      if (!p.eligible) continue;
      for (const r of this.fleetCandidates(p.fleet)) {
        if (r.status === S.IDLE || r.status === S.COMPLETED || r.status === S.CHARGING) this.setStatus(r, S.BIDDING, `Fleet bidding on ${t.label}`);
      }
    }
    this.touch(t);
  }

  private openBidding(t: SimTask) {
    t.status = T.BIDDING;
    t.bids = t.participants
      .filter(p => p.eligible)
      .map(p => ({ fleet: p.fleet, amrId: null, state: 'pending', cost: null, eta: null, revealAt: this.time + 0.4 + this.rng() * 1.6 }));
    t.phaseAt = this.time + 2.8;
    this.touch(t);
  }

  /** Each fleet adapter bids with its cheapest robot: travel time + patrol time + small battery penalty. */
  private collectBids(t: SimTask) {
    let changed = false;
    for (const b of t.bids) {
      if (b.state === 'withdrawn') continue;
      if (b.state === 'submitted' && b.amrId && this.unavailable(this.robot(b.amrId)!)) b.state = 'pending';
      if (b.state !== 'pending' || this.time < b.revealAt) continue;
      let best: { r: SimRobot; cost: number; eta: number } | null = null;
      for (const r of this.fleetCandidates(b.fleet)) {
        const plan = this.planTask(r, t.nodeIds);
        if (!plan) continue;
        const eta = plan.length / r.spec.vMax + t.nodeIds.length * DWELL;
        const cost = Math.round((eta + (100 - r.soc) * 0.3) * 10) / 10;
        if (!best || cost < best.cost) best = { r, cost, eta };
      }
      if (!best) b.state = 'withdrawn';
      else Object.assign(b, { state: 'submitted', amrId: best.r.id, cost: best.cost, eta: Math.round(best.eta) });
      changed = true;
    }
    if (changed) this.touch(t);
  }

  private award(t: SimTask) {
    const valid = t.bids.filter(b => b.state === 'submitted' && b.amrId && !this.unavailable(this.robot(b.amrId)!));
    if (!valid.length) return this.queue(t, 'No valid bids');
    const win = valid.reduce((a, b) => (b.cost! < a.cost! ? b : a));
    const r = this.robot(win.amrId!)!;
    t.winnerFleet = win.fleet;
    t.winnerId = r.id;
    t.status = T.AWARDED;
    t.phaseAt = this.time + 1.4;
    t.note = `${win.fleet} cost ${win.cost}`;
    r.taskId = t.id;
    r.route = null;
    this.setStatus(r, S.DISPATCHED, `Won ${t.label}`);
    this.releaseBidders();
    this.touch(t);
    this.emit('ok', `${win.fleet} won ${t.label} → ${r.id}`);
  }

  private dispatch(t: SimTask) {
    const r = t.winnerId ? this.robot(t.winnerId) : undefined;
    const plan = r && r.taskId === t.id ? this.planTask(r, t.nodeIds) : null;
    if (!r || !plan) {
      if (r?.taskId === t.id) r.taskId = null;
      return this.queue(t, 'Route planning failed');
    }
    this.setRoute(r, plan.points, 'task');
    t.status = T.DISPATCHED;
    t.phaseAt = this.time + 1.0;
    t.note = `${r.id} · ${plan.length.toFixed(1)} m route`;
    t.paused = this.stopped(r);
    this.touch(t);
  }

  private beginExecution(t: SimTask) {
    t.status = T.EXECUTING;
    this.touch(t);
    const r = t.winnerId ? this.robot(t.winnerId) : undefined;
    if (r && r.taskId === t.id) this.setStatus(r, S.EXECUTING, `Patrolling ${t.label}`);
  }

  private queue(t: SimTask, reason: string) {
    const first = t.status !== T.QUEUED;
    t.status = T.QUEUED;
    t.note = reason;
    t.participants = [];
    t.bids = [];
    t.winnerFleet = null;
    t.winnerId = null;
    t.phaseAt = this.time + 3;
    this.releaseBidders();
    this.touch(t);
    if (first) this.emit('warn', `Task ${t.label} queued — ${reason}`);
  }

  private releaseBidders() {
    const bidding = new Set<string>();
    for (const t of this.tasks.values()) {
      if (t.status !== T.ALLOCATING && t.status !== T.BIDDING) continue;
      for (const p of t.participants) if (p.eligible) bidding.add(p.fleet);
    }
    for (const r of this.robots) {
      if (r.status !== S.BIDDING || (bidding.has(r.spec.fleet) && !this.unavailable(r))) continue;
      if (this.atDock(r)) this.setStatus(r, S.CHARGING, `Docked at ${this.nodeName(r.dockId)}`);
      else if (r.route) this.setStatus(r, S.RETURNING, `Returning → ${this.nodeName(r.dockId)}`);
      else this.setStatus(r, S.IDLE, 'Awaiting task');
    }
  }

  private syncPause() {
    for (const t of this.tasks.values()) {
      if (TERMINAL_TASK.has(t.status) || !t.winnerId) continue;
      const r = this.robot(t.winnerId)!;
      const paused = r.taskId === t.id && this.stopped(r);
      if (paused !== t.paused) {
        t.paused = paused;
        this.touch(t);
      }
    }
  }

  private stepDemo() {
    if (!this.demoTraffic || this.fleetEstop || this.time < this.nextDemoAt) return;
    this.nextDemoAt = this.time + 18 + this.rng() * 14;
    const active = [...this.tasks.values()].filter(t => !TERMINAL_TASK.has(t.status)).length;
    if (active >= 3) return;
    const patrol = this.site.nodes.filter(n => n.kind === 'patrol').map(n => n.id);
    const roll = this.rng();
    const k = roll < 0.45 ? 1 : roll < 0.8 ? 2 : 3;
    const pick: string[] = [];
    while (pick.length < k) {
      const id = patrol[Math.floor(this.rng() * patrol.length)];
      if (!pick.includes(id)) pick.push(id);
    }
    this.submitTask({ type: 'patrol', nodeIds: pick }, 'demo');
  }

  // ── Planning on the directed nav graph ──────────────────────────────────

  private planFrom(r: SimRobot, targetId: string): { points: PathPoint[]; length: number } | null {
    const start = r.edge ? r.edge[1] : this.nearestNodeId(r);
    const ids = shortestPath(this.graph, start, targetId);
    if (!ids) return null;
    const pts = this.idsToPoints(ids);
    return { points: [{ x: r.x, y: r.y }, ...pts], length: dist(r, pts[0]) + polylineLength(pts) };
  }

  private planTask(r: SimRobot, nodeIds: string[]) {
    const first = this.planFrom(r, nodeIds[0]);
    if (!first) return null;
    const points = [...first.points];
    points[points.length - 1] = { ...points[points.length - 1], stop: 0 };
    for (let i = 1; i < nodeIds.length; i++) {
      const ids = shortestPath(this.graph, nodeIds[i - 1], nodeIds[i]);
      if (!ids) return null;
      const seg = this.idsToPoints(ids).slice(1);
      if (!seg.length) continue;
      seg[seg.length - 1].stop = i;
      points.push(...seg);
    }
    return { points, length: polylineLength(points) };
  }

  private setRoute(r: SimRobot, points: PathPoint[], purpose: PathPurpose) {
    const hard = points.map((p, i) => {
      if (i === points.length - 1 || p.stop !== undefined) return true;
      if (i === 0) return false;
      const a = Math.atan2(p.y - points[i - 1].y, p.x - points[i - 1].x);
      const b = Math.atan2(points[i + 1].y - p.y, points[i + 1].x - p.x);
      return Math.abs(wrap(b - a)) > 0.3;
    });
    r.route = { points, next: 1, purpose, hard };
    r.dwell = 0;
  }

  private nearestNodeId(p: Point) {
    let best = '';
    let bd = Infinity;
    for (const n of this.graph.nodes.values()) {
      const d = dist(p, n);
      if (d < bd) { bd = d; best = n.id; }
    }
    return best;
  }

  private idsToPoints(ids: string[]): PathPoint[] {
    return ids.map(id => {
      const n = this.graph.nodes.get(id)!;
      return { x: n.x, y: n.y, nodeId: id };
    });
  }

  // ── Publishing ──────────────────────────────────────────────────────────

  private publishAmrs() {
    this.sink.upsertAmrs(this.robots.map(r => this.publicAmr(r)));
  }

  private voltage(r: SimRobot) {
    const { vEmpty, vFull } = r.spec.battery;
    return vEmpty + (r.soc / 100) * (vFull - vEmpty);
  }

  private publicAmr(r: SimRobot): Amr {
    return {
      id: r.id,
      name: r.id,
      fleet: r.spec.fleet,
      model: r.spec.model,
      color: r.spec.color,
      homeNodeId: r.dockId,
      pose: { x: r.x, y: r.y, yaw: r.yaw },
      velocity: { v: r.v, w: r.w },
      battery: { soc: r.soc, voltage: this.voltage(r), charging: r.status === S.CHARGING },
      status: r.status,
      estop: { self: r.estop, fleet: this.fleetEstop },
      taskId: r.taskId,
      detail: r.detail,
      path: r.route ? { points: r.route.points, next: r.route.next, purpose: r.route.purpose } : null,
      topics: this.topics(r),
      control: r.manual ? 'manual' : 'rmf',
      navGoal: r.navGoal,
    };
  }

  private topics(r: SimRobot): TopicSample[] {
    const ns = `/${r.id}`;
    const stopped = this.stopped(r);
    const jitter = (hz: number) => Math.round(hz * (0.97 + this.noise() * 0.06) * 10) / 10;
    const task = r.taskId ? this.tasks.get(r.taskId) : undefined;
    const nav = !r.route ? 'IDLE' : stopped ? 'CANCELED' : r.dwell > 0 ? 'SUCCEEDED' : 'EXECUTING';
    const v = this.voltage(r);
    const b = r.spec.battery;
    return [
      { name: `${ns}/amcl_pose`, type: 'geometry_msgs/PoseWithCovarianceStamped', hz: Math.abs(r.v) > 0.02 ? jitter(5) : 0,
        value: `x ${r.x.toFixed(2)}  y ${(-r.y).toFixed(2)}  θ ${((-r.yaw * 180) / Math.PI).toFixed(0)}°` },
      { name: `${ns}/odom`, type: 'nav_msgs/Odometry', hz: jitter(30), value: `v ${r.v.toFixed(2)} m/s  ω ${r.w.toFixed(2)} rad/s` },
      { name: `${ns}/cmd_vel`, type: 'geometry_msgs/Twist', hz: stopped || !r.route ? 0 : jitter(20), value: `${r.spec.holonomic ? 'vy' : 'vx'} ${r.v.toFixed(2)}` },
      { name: b.topic, type: b.type, hz: jitter(1), value: b.milli ? `${Math.round(v * 1000)} mV` : `${v.toFixed(2)} V` },
      { name: `${ns}/scan`, type: 'sensor_msgs/LaserScan', hz: jitter(r.id === 'limo2' ? 6 : 10), value: 'LaserScan' },
      { name: `${ns}/navigate_to_pose`, type: 'nav2_msgs/action/NavigateToPose', hz: jitter(2), value: nav },
      { name: '/tf', type: 'tf2_msgs/TFMessage', hz: jitter(20), value: `map → ${r.spec.baseFrame}${task ? ` · ${task.label} ${task.progress.visited}/${task.progress.total}` : ''}` },
    ];
  }

  private touch(t: SimTask) {
    t.updatedAt = Date.now();
    this.sink.upsertTask({
      id: t.id,
      label: t.label,
      type: t.type,
      origin: t.origin,
      nodeIds: [...t.nodeIds],
      status: t.status,
      createdAt: t.createdAt,
      updatedAt: t.updatedAt,
      participants: t.participants.map(p => ({ ...p })),
      bids: t.bids.map(({ revealAt: _revealAt, ...b }) => ({ ...b })),
      winnerFleet: t.winnerFleet,
      winnerId: t.winnerId,
      progress: { ...t.progress },
      paused: t.paused,
      note: t.note,
    });
  }

  // ── Helpers ─────────────────────────────────────────────────────────────

  private stopped = (r: SimRobot) => r.estop || this.fleetEstop;
  private robot = (id: string) => this.robots.find(r => r.id === id);
  private nodeName = (id: string | null) => {
    const n = id ? this.graph?.nodes.get(id) : undefined;
    return n ? nodeLabel(n) : id ?? '—';
  };
  private setStatus(r: SimRobot, s: AmrStatus, detail?: string) {
    r.status = s;
    if (detail !== undefined) r.detail = detail;
  }
  private emit(level: EventLevel, message: string) {
    this.sink.event({ level, message, at: Date.now() });
  }
  private after(sec: number, fn: () => void) {
    this.timers.push({ at: this.time + sec, fn });
  }
}
