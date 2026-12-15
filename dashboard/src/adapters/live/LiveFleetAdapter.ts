import type { FleetAdapter, FleetSink } from '../FleetAdapter';
import {
  AmrStatus,
  TaskStatus as T,
  fromRosPose,
  nodeLabel,
  toRosPose,
  type Amr,
  type AmrPath,
  type Bid,
  type MapNode,
  type Participant,
  type PathPoint,
  type Point,
  type Pose,
  type SiteMap,
  type Task,
  type TaskSpec,
  type TopicSample,
} from '../../core/models';
import { buildGraph, routeThrough, type Graph } from '../../core/graph';
import { FLEETS, ROBOTS, loadSite, type RobotSpec } from '../mock/MockFleetAdapter';
import { deliveryStageText } from '../../core/delivery';
import {
  systemCall,
  useSystem,
  type RmfRobotState,
  type RmfSnapshot,
  type RmfTaskRecord,
  type RobotStack,
  type RobotTelemetry,
  type StageName,
  type SystemSnapshot,
  type Telemetry,
} from '../../state/systemStore';

const STAGE_LABEL: Record<StageName, string> = { clock: 'clock check', router: 'Zenoh router', bringup: 'bringup', nav: 'Nav2', watchdog: 'RMF watchdog', vda: 'VDA 5050 node' };
const MOVING_V = 0.02; // m/s
const MOVING_W = 0.05; // rad/s
const NO_ANSWER_MS = 8_000; // not answered by now: the bridge is resending it (same request id)
const SNAP_M = 0.2; // an itinerary point this close to a graph vertex is that vertex
const AT_NODE_M = 0.35; // a robot this close to a vertex is "at" it

// RMF runs a whole auction in ~2 s. To make allocation → bidding → winner readable (as in the simulator), the
// task card advances at most one stage per hold time; the robots and their routes are never delayed.
const FLOW: Task['status'][] = [T.CREATED, T.ALLOCATING, T.BIDDING, T.AWARDED, T.DISPATCHED, T.EXECUTING, T.COMPLETED];
const HOLD_MS: Partial<Record<Task['status'], number>> = {
  [T.CREATED]: 600,
  [T.ALLOCATING]: 1500,
  [T.BIDDING]: 3200,
  [T.AWARDED]: 2200,
  [T.DISPATCHED]: 1000,
};
const BID_REVEAL_MS = 700; // bids appear one after another while "Bidding" is shown

/**
 * The live fleet. Two sources, both relayed by the control server from server/fleet_bridge.py:
 * - robot topics (pose, battery, speed) — works as soon as a robot stack is up, RMF or not;
 * - the Open-RMF task flow (request → dispatcher → auction → bids → award → execution) and each robot's
 *   itinerary in the traffic schedule, i.e. the lanes RMF planned, drawn node by node.
 * Tasks are generated like ~/ros2_fleet/scripts/tasks/wms_v2.py (one patrol request per place, see fleet_bridge.py).
 */
export class LiveFleetAdapter implements FleetAdapter {
  readonly capabilities = { estop: true };
  private sink: FleetSink | null = null;
  private site: SiteMap | null = null;
  private graph: Graph | null = null;
  private byName = new Map<string, string>(); // RMF place name → map node id
  private lastPose = new Map<string, Pose>();
  private taskSig = new Map<string, string>();
  private shown = new Map<string, { status: Task['status']; since: number }>(); // paced display stage per task
  private progress = new Map<string, number>(); // robot+plan → furthest route index reached (monotonic)
  private shownTasks = new Map<string, Task>();
  /** robot → manual Nav2 goal (dashboard frame), shown on the map until that goal has ended.
   *  prevGoal: newest Nav2 goal id when we sent ours; ours: the id Nav2 gave our goal (first new id seen). */
  private manualGoals = new Map<string, { pose: Pose; sentAt: number; prevGoal: string | null; ours: string | null }>();
  private routeProgress = new Map<string, { done: number; total: number; robot: string }>(); // task key → nodes
  private unsubs: (() => void)[] = [];
  private tick: ReturnType<typeof setInterval> | undefined;

  connect(sink: FleetSink) {
    this.sink = sink;
    sink.setFleet({ fleets: FLEETS, demoTraffic: false, connection: { source: 'live', status: 'connecting', detail: 'Loading site…' } });
    loadSite()
      .then(site => {
        if (this.sink !== sink) return;
        this.site = site;
        this.graph = buildGraph(site);
        for (const n of site.nodes) if (n.name) this.byName.set(n.name, n.id);
        sink.setMap(site);
        this.unsubs.push(useSystem.getState().connect());
        this.unsubs.push(useSystem.subscribe(() => this.refresh()));
        this.tick = setInterval(() => this.refresh(), 400); // paced task stages, auction window, "no answer"
        this.refresh();
      })
      .catch(err => sink.event({ level: 'err', message: `Could not load the site: ${err instanceof Error ? err.message : String(err)}`, at: Date.now() }));
  }

  disconnect() {
    clearInterval(this.tick);
    this.unsubs.splice(0).forEach(u => u());
    this.sink = null;
  }

  // ── state → dashboard ──────────────────────────────────────────────────

  private refresh() {
    const sink = this.sink;
    if (!sink || !this.site) return;
    const { link, snap, telemetry, rmf } = useSystem.getState();
    const now = Date.now();

    const recs = rmf?.tasks ?? [];
    const byTaskId = new Map(recs.filter(r => r.task_id).map(r => [r.task_id!, r]));
    const amrs = ROBOTS.map(spec => this.amr(spec, telemetry?.robots[spec.id], snap?.robots[spec.id], rmf, byTaskId));
    // node-by-node progress of each executing task, from its robot's route (same numbers on both cards)
    this.routeProgress.clear();
    for (const a of amrs)
      if (a.taskId && a.path) {
        const nodes = a.path.points.filter(p => p.nodeId);
        const done = a.path.points.slice(0, a.path.next).filter(p => p.nodeId).length;
        this.routeProgress.set(a.taskId, { done: Math.min(done, nodes.length), total: nodes.length, robot: a.id });
      }
    if (rmf) {
      for (const r of recs) {
        const task = this.task(r, rmf, now);
        this.shownTasks.set(task.id, task);
        const rp = this.routeProgress.get(r.key);
        const sig = `${task.status}|${r.updated}|${task.bids.map(b => b.state).join()}|${task.note}|${task.progress.visited}|${rp?.done}/${rp?.total}`;
        if (this.taskSig.get(r.key) === sig) continue;
        this.taskSig.set(r.key, sig);
        sink.upsertTask(task);
      }
      // 2026-11-28: a card the bridge no longer reports (bridge or RMF restarted) must not stay "Dispatched" and keep
      // its robot looking busy: close it as cancelled.
      const known = new Set(recs.map(r => r.key));
      for (const [id, t] of this.shownTasks)
        if (!known.has(id) && !TERMINAL.has(t.status)) {
          const lost = { ...t, status: T.CANCELLED, note: 'lost: no longer known to RMF / the dashboard bridge', updatedAt: now };
          this.shownTasks.set(id, lost);
          sink.upsertTask(lost);
        }
    }

    sink.upsertAmrs(amrs);
    const anyStopped = Object.keys(rmf?.estop ?? {}).length > 0;
    if (!anyStopped && this.globalEstop) this.globalEstop = false;
    sink.setFleet({ connection: connection(link, telemetry, rmf, snap), estop: this.globalEstop && anyStopped });
  }

  private nodeId(place: string) {
    return this.byName.get(place) ?? null;
  }

  private refNode(kind: 'place' | 'graph-wp', target: string) {
    return kind === 'graph-wp' ? (this.graph?.nodes.has(`v${target}`) ? `v${target}` : null) : this.nodeId(target);
  }

  private nearestNode(p: Point, within: number): MapNode | null {
    let best: MapNode | null = null;
    let bd = within;
    for (const n of this.site!.nodes) {
      const d = Math.hypot(n.x - p.x, n.y - p.y);
      if (d < bd) {
        bd = d;
        best = n;
      }
    }
    return best;
  }

  /** The stage the task card shows: RMF's real stage, but advancing at most one step per hold time. */
  private paced(key: string, real: Task['status'], now: number): Task['status'] {
    const ri = FLOW.indexOf(real);
    const cur = this.shown.get(key);
    if (ri < 0) {
      // failed / cancelled / queued (no answer): show at once
      this.shown.set(key, { status: real, since: now });
      return real;
    }
    if (!cur || FLOW.indexOf(cur.status) < 0) {
      const first = { status: real === T.COMPLETED && !cur ? real : FLOW[0], since: now };
      this.shown.set(key, first);
      return first.status;
    }
    let si = FLOW.indexOf(cur.status);
    if (ri > si && now - cur.since >= (HOLD_MS[cur.status] ?? 0)) {
      si += 1;
      this.shown.set(key, { status: FLOW[si], since: now });
    } else if (ri < si) {
      this.shown.set(key, { status: real, since: now });
      return real;
    }
    return FLOW[si];
  }

  private task(r: RmfTaskRecord, rmf: RmfSnapshot, now: number): Task {
    const alive = (f: string) => !!rmf.fleets[f]?.alive || (rmf.heartbeat[f] ?? Infinity) < 3000;
    const real = taskStatus(r, now);
    // Tasks that finished before this page opened are shown as they are, not replayed.
    const replay = now - r.created < 120_000 || !TERMINAL.has(real.status);
    const status = replay ? this.paced(r.key, real.status, now) : real.status;
    const shownSince = this.shown.get(r.key)?.since ?? now;

    const participants: Participant[] = FLEETS.map(f => {
      const n = Object.keys(rmf.fleets[f.name]?.robots ?? {}).length;
      return alive(f.name) || r.bids[f.name]
        ? { fleet: f.name, eligible: true, reason: `${n} robot${n === 1 ? '' : 's'} registered in RMF`, available: n }
        : { fleet: f.name, eligible: false, reason: 'fleet adapter not running — cannot bid', available: 0 };
    });

    // Bids, revealed one after another while the card shows "Bidding".
    const bidders = FLEETS.filter(f => r.bids[f.name] || (r.times.auction && alive(f.name)));
    const bids: Bid[] = bidders.map((f, i) => {
      const b = r.bids[f.name];
      const revealed = status !== T.BIDDING || now - shownSince >= (i + 1) * BID_REVEAL_MS;
      if (!b || !revealed) return { fleet: f.name, amrId: null, state: 'pending', cost: null, eta: null };
      return {
        fleet: f.name,
        amrId: b.robot,
        state: b.has_proposal ? 'submitted' : 'withdrawn',
        cost: b.cost,
        eta: b.finish ? Math.max(0, (b.finish - (r.times.auction ?? now)) / 1000) : null,
      };
    });
    if (status !== T.BIDDING) for (const b of bids) if (b.state === 'pending') b.state = 'withdrawn';

    const lastLeg = r.legs[r.legs.length - 1];
    const nodeIds = r.places.length
      ? r.places.map(p => this.nodeId(p) ?? p)
      : lastLeg
        ? [this.refNode(lastLeg.kind, lastLeg.target) ?? lastLeg.target]
        : [];
    const total = Math.max(1, nodeIds.length);
    const placesDone = new Set(r.legs.filter(l => l.kind === 'place' && l.status === 'completed' && r.places.includes(l.target)).map(l => l.target)).size;
    const visited = status === T.COMPLETED ? total : Math.min(total, placesDone);

    const showWinner = FLOW.indexOf(status) >= FLOW.indexOf(T.AWARDED) || status === T.FAILED || status === T.CANCELLED;
    return {
      id: r.key,
      label: taskLabel(r),
      type: String(r.state?.category ?? r.category).toLowerCase() === 'delivery' ? 'delivery' : 'patrol',
      origin: r.origin,
      nodeIds,
      status,
      createdAt: r.created,
      updatedAt: TERMINAL.has(real.status) && r.state?.finish ? Math.min(r.updated, r.state.finish) : r.updated,
      participants,
      bids,
      // The fleet adapter may hand the task to another robot of its fleet than the one it bid with:
      // assigned_to (task state) is who really executes it, expected_robot_name only who was bid.
      winnerFleet: showWinner ? r.assigned?.fleet ?? r.dispatch?.fleet ?? null : null,
      winnerId: showWinner ? r.assigned?.robot ?? r.dispatch?.robot ?? null : null,
      progress: { visited, total },
      paused: false,
      note: real.note,
      rmf: {
        taskId: r.task_id,
        requestId: r.request_id,
        requester: r.requester,
        category: r.state?.category ?? r.category,
        places: r.places,
        timeline: r.timeline,
        legs: r.legs.map(l => ({ target: l.kind === 'graph-wp' ? `wp ${l.target}` : l.target, nodeId: this.refNode(l.kind, l.target), status: l.status })),
        waiting: r.waiting,
        stage: r.stage ?? null,
        estimateMs: r.state?.estimate_ms ?? null,
        times: r.times,
        bidWindowS: r.bid_window_s,
        route: this.routeProgress.get(r.key) ?? null,
      },
    };
  }

  private amr(
    spec: RobotSpec,
    t: RobotTelemetry | undefined,
    stack: RobotStack | undefined,
    rmf: RmfSnapshot | null,
    byTaskId: Map<string, RmfTaskRecord>,
  ): Amr {
    const dock = this.site!.nodes.find(n => n.robotId === spec.id);
    const dockPose: Pose = { x: dock?.x ?? 0, y: dock?.y ?? 0, yaw: fromRosPose({ x: 0, y: 0, yaw: (spec.dockYawDeg * Math.PI) / 180 }).yaw };
    const online = !!t?.online;
    const runningStage = stack ? (Object.keys(stack.stages) as StageName[]).find(s => stack.stages[s] === 'running' || stack.stages[s] === 'pending') : undefined;
    const starting = !!runningStage; // drivers publish odom during bringup: "starting" wins until the launcher is done

    const fleetAlive = !!rmf?.fleets[spec.fleet]?.alive;
    const rr: RmfRobotState | undefined = fleetAlive ? rmf?.fleets[spec.fleet]?.robots[spec.id] : undefined;
    const rec = rr?.task_id ? byTaskId.get(rr.task_id) : undefined;

    let pose = this.lastPose.get(spec.id);
    let poseSource: 'tf' | 'amcl_pose' | 'dock' | 'last' = pose ? 'last' : 'dock';
    const poseStamp = online && t?.pose?.stamp ? t.pose.stamp : undefined;
    if (online && t?.pose) {
      pose = fromRosPose(t.pose);
      poseSource = t.pose.src;
      this.lastPose.set(spec.id, pose);
    }
    pose ??= dockPose;

    const v = t?.odom?.v ?? 0;
    const w = t?.odom?.w ?? 0;
    const moving = online && (Math.abs(v) > MOVING_V || Math.abs(w) > MOVING_W);
    // A manual Nav2 goal arrow stays until that goal has ENDED: Nav2 reports it succeeded / aborted / canceled, or a
    // newer goal (RMF or another manual one) replaced it. Fallbacks for a bridge without Nav2 status: the robot
    // stopped at the goal, or it never started driving within 15 s (goal rejected); the robot going offline.
    const mg = this.manualGoals.get(spec.id);
    let navGoal: Pose | null = mg?.pose ?? null;
    if (mg) {
      const nav = t?.nav;
      if (nav && nav.goal !== mg.prevGoal && !mg.ours && nav.status <= 2) mg.ours = nav.goal;
      const ended = !!mg.ours && (nav?.goal !== mg.ours || nav.status >= 4);
      const atGoal = !moving && Math.hypot(pose.x - mg.pose.x, pose.y - mg.pose.y) < 0.35;
      const neverStarted = !mg.ours && !moving && Date.now() - mg.sentAt > 15_000;
      if (!online || ended || atGoal || neverStarted) {
        this.manualGoals.delete(spec.id);
        navGoal = null;
      }
    }
    // RMF's plan for this robot: its task route, or (no task) its idle behaviour, e.g. back to the charger.
    const plan = rmf?.plans?.[spec.id];
    const homing = online && !rec && !!rr && !!plan && plan.points.length > 1 && rr.status === 'idle' && !this.atDock(pose, dock);
    const path = online && rec ? this.path(spec.id, rec, rmf, pose) : homing ? this.path(spec.id, null, rmf, pose) : null;
    const graphPos = online ? this.graphPosition(pose, path) : null;
    const name = (id: string | null) => (id ? nodeLabel(this.graph!.nodes.get(id)!) : '');

    // What the task cards currently show for this robot's fleet (auction in progress, award pending …).
    const shownTasks = [...this.shownTasks.values()];
    const auction = shownTasks.find(x => (x.status === T.ALLOCATING || x.status === T.BIDDING) && x.participants.some(p => p.fleet === spec.fleet && p.eligible));
    const awarded = shownTasks.find(x => (x.status === T.AWARDED || x.status === T.DISPATCHED) && x.winnerId === spec.id);

    let status: AmrStatus;
    let detail: string;
    let taskId: string | null = rec?.key ?? null;
    if (starting) {
      status = AmrStatus.STARTING;
      detail = `Starting · ${STAGE_LABEL[runningStage!]}…${online ? ' (drivers up)' : ''}`;
    } else if (!online) {
      status = AmrStatus.OFFLINE;
      detail =
        stack?.result === 'fail'
          ? `Start failed: ${stack.detail}`
          : stack?.status?.reachable === false
            ? 'Not on the Fleet Wi-Fi'
            : t?.lastSeenS != null
              ? `Stack off · last data ${fmtAgo(t.lastSeenS)} ago`
              : 'Stack off';
    } else if (navGoal && !rec) {
      status = AmrStatus.MANUAL;
      detail = moving ? 'Manual · driving to Nav2 goal' : 'Manual · Nav2 goal set';
    } else if (rr?.status === 'working' && rec) {
      status = rec.origin === 'system' ? AmrStatus.RETURNING : AmrStatus.EXECUTING;
      const deliv = deliveryStageText(rec.stage, rec.places, rec.times);
      detail = rec.waiting ? `Waiting for traffic: ${rec.waiting.join(', ')}` : deliv ? `Delivery · ${deliv.text}` : '';
    } else if (homing && path && path.next < path.points.length) {
      status = AmrStatus.RETURNING;
      detail = `Returning to ${dock ? nodeLabel(dock) : 'its dock'} (RMF idle behaviour: charge)`;
    } else if (awarded) {
      status = AmrStatus.DISPATCHED;
      taskId = awarded.id;
      detail = '';
    } else if (auction && rr) {
      status = AmrStatus.BIDDING;
      detail = `Fleet bidding on ${auction.label}`;
    } else if (rr?.status === 'charging') {
      status = AmrStatus.CHARGING;
      detail = graphPos?.at ? `Docked at ${name(graphPos.at)}` : 'Charging';
    } else if (rr?.status === 'error') {
      status = AmrStatus.ERROR;
      detail = 'RMF reports an error';
    } else {
      status = moving ? AmrStatus.MOVING : AmrStatus.IDLE;
      detail = rr ? (graphPos?.at ? `Idle at ${name(graphPos.at)}` : 'Idle') : 'Stack up · RMF fleet adapter not running';
    }

    return {
      id: spec.id,
      name: spec.id,
      fleet: spec.fleet,
      model: spec.model,
      color: spec.color,
      homeNodeId: dock?.id ?? '',
      pose,
      poseStamp,
      velocity: { v, w },
      battery: {
        soc: online && t?.battery ? t.battery.soc : rr ? rr.battery * 100 : 0,
        voltage: t?.battery?.volts ?? 0,
        charging: rr?.status === 'charging',
      },
      status,
      estop: { self: !!rmf?.estop?.[spec.id] && !this.globalEstop, fleet: !!rmf?.estop?.[spec.id] && this.globalEstop },
      taskId,
      detail,
      path,
      topics: topics(spec, t),
      control: navGoal ? 'manual' : 'rmf',
      navGoal,
      live: {
        online,
        lastSeenS: t?.lastSeenS ?? null,
        localization: null,
        poseSource,
        batteryKnown: (!!t?.battery && online) || !!rr,
        stage: starting ? STAGE_LABEL[runningStage!] : null,
        graph: graphPos,
      },
    };
  }

  /**
   * The route RMF planned for this robot's task, as graph nodes and lanes: the robot's itinerary in the
   * traffic schedule snapped onto the nav graph; without an itinerary, the lanes from the task's start node
   * through RMF's movement targets on the directed lane graph.
   */
  private path(robot: string, r: RmfTaskRecord | null, rmf: RmfSnapshot | null, pose: Pose): AmrPath | null {
    const plan = rmf?.plans?.[robot];
    let pts: PathPoint[] = [];
    let planKey = `${robot}:${r?.key ?? 'idle'}`;
    if (plan && plan.points.length > 1) {
      planKey += `:${plan.plan}`;
      for (const [x, y] of plan.points) {
        const p = fromRosPose({ x, y, yaw: 0 });
        const n = this.nearestNode(p, SNAP_M);
        const pt: PathPoint = n ? { x: n.x, y: n.y, nodeId: n.id } : { x: p.x, y: p.y };
        const last = pts[pts.length - 1];
        if (last && ((pt.nodeId && last.nodeId === pt.nodeId) || Math.hypot(last.x - pt.x, last.y - pt.y) < 0.02)) continue;
        pts.push(pt);
      }
    } else if (r?.legs.length) {
      const ids = [
        ...(r.start ? [this.refNode(r.start.kind, r.start.target)] : []),
        ...r.legs.map(l => this.refNode(l.kind, l.target)),
      ].filter((x, i, a): x is string => !!x && x !== a[i - 1]);
      const route = ids.length > 1 ? routeThrough(this.graph!, ids) : ids;
      pts = (route ?? ids).map(id => {
        const n = this.graph!.nodes.get(id)!;
        return { x: n.x, y: n.y, nodeId: id };
      });
    }
    if (pts.length < 2) return null;
    // stop markers at the task's places
    r?.places.forEach((place, i) => {
      const id = this.nodeId(place);
      for (let k = pts.length - 1; k >= 0; k--)
        if (pts[k].nodeId === id) {
          pts[k] = { ...pts[k], stop: i };
          break;
        }
    });
    // progress along the route: the segment nearest to the robot; never moves backwards within one plan
    let best = 1;
    let bd = Infinity;
    for (let i = 1; i < pts.length; i++) {
      const d = distToSegment(pose, pts[i - 1], pts[i]);
      if (d < bd - 1e-6) {
        bd = d;
        best = i;
      }
    }
    const legsDone = !!r?.legs.length && r.legs.every(l => l.status === 'completed');
    const next = legsDone || r?.state?.status === 'completed' ? pts.length : Math.max(best, this.progress.get(planKey) ?? 1);
    this.progress.set(planKey, next);
    return { points: pts, next, purpose: !r || r.origin === 'system' ? 'charge' : 'task' };
  }

  private atDock(pose: Pose, dock: MapNode | undefined) {
    return !!dock && Math.hypot(pose.x - dock.x, pose.y - dock.y) < AT_NODE_M;
  }

  /** Where the robot is on the nav graph: at a node, or on the lane between two route nodes. */
  private graphPosition(pose: Pose, path: AmrPath | null): NonNullable<Amr['live']>['graph'] {
    const at = this.nearestNode(pose, AT_NODE_M);
    if (at) return { at: at.id, from: null, to: null };
    if (path && path.next > 0 && path.next < path.points.length) {
      // name the lane by the closest NAMED route nodes behind and ahead (junctions have no names)
      const named = (i: number) => {
        const id = path.points[i]?.nodeId;
        return id && this.graph!.nodes.get(id)?.name ? id : null;
      };
      let from: string | null = null;
      let to: string | null = null;
      for (let i = path.next - 1; i >= 0 && !from; i--) from = named(i);
      for (let i = path.next; i < path.points.length && !to; i++) to = named(i);
      return { at: null, from: from ?? path.points[path.next - 1].nodeId ?? null, to: to ?? path.points[path.next].nodeId ?? null };
    }
    const near = this.nearestNode(pose, 1.0);
    return { at: null, from: near?.id ?? null, to: null };
  }

  // ── commands ────────────────────────────────────────────────────────────

  private placesOf(spec: TaskSpec) {
    const nodes = this.site?.nodes ?? [];
    return spec.nodeIds.map(id => nodes.find(n => n.id === id)?.name || id);
  }

  async submitTasks(specs: TaskSpec[], origin: 'operator' | 'demo'): Promise<string[]> {
    // Request ids stay unique through their uuid suffix, like wms_v2.py: wms_dash1_1a2b3c4d, wms_task7_….
    // delivery: places = [pick-up, drop-off] plus payload + handler (fleet_bridge.py builds the RMF request)
    const tasks = specs.map((s, i) =>
      s.type === 'delivery'
        ? { prefix: s.prefix ?? `deliv${i + 1}`, kind: 'delivery', places: this.placesOf(s), payload: s.payload, handler: s.handler }
        : { prefix: s.prefix ?? `dash${i + 1}`, places: this.placesOf(s) },
    );
    const res = await systemCall<{ request_ids: string[] }>('tasks/submit', { origin, tasks });
    this.sink?.event({ level: 'ok', message: `${tasks.length} task${tasks.length === 1 ? '' : 's'} sent to the RMF dispatcher`, at: Date.now() });
    return res.request_ids;
  }

  async submitTask(spec: TaskSpec): Promise<string> {
    return (await this.submitTasks([spec], 'operator'))[0];
  }

  async cancelTask(key: string) {
    const r = useSystem.getState().rmf?.tasks.find(t => t.key === key);
    if (!r?.task_id) {
      this.sink?.event({ level: 'warn', message: 'This task has no RMF task id yet — it cannot be cancelled before the dispatcher accepts it.', at: Date.now() });
      return;
    }
    await systemCall('tasks/cancel', { task_ids: [r.task_id] });
    this.sink?.event({ level: 'info', message: `Cancel sent for ${r.task_id}`, at: Date.now() });
  }

  async cancelAllTasks() {
    const ids = (useSystem.getState().rmf?.tasks ?? []).filter(r => r.task_id && !isTerminal(r)).map(r => r.task_id!);
    if (!ids.length) return;
    await systemCall('tasks/cancel', { task_ids: ids });
    this.sink?.event({ level: 'info', message: `Cancel sent for ${ids.length} task${ids.length === 1 ? '' : 's'}`, at: Date.now() });
  }

  /** Every fleet config has finishing_request: charge, so robots drive back to their docks once their queue is empty. */
  async sendAllHome() {
    await this.cancelAllTasks();
    this.sink?.event({ level: 'info', message: 'Robots return to their docks once their tasks are cancelled (finishing request: charge).', at: Date.now() });
  }

  // ── manual control (RViz-style), for lost localization or debugging; poses are in the dashboard frame ──
  private async manual(path: string, robot: string, pose?: Pose) {
    const ros = pose ? toRosPose(pose) : undefined;
    try {
      const r = await systemCall<{ text: string }>(`robot/${path}`, { robot, ...ros });
      this.sink?.event({ level: 'ok', message: r.text, at: Date.now() });
    } catch (e) {
      this.sink?.event({ level: 'err', message: `${robot}: ${(e as Error).message}`, at: Date.now() });
    }
  }
  setInitialPose(robot: string, pose: Pose) {
    return this.manual('initialpose', robot, pose);
  }
  async sendNavGoal(robot: string, pose: Pose) {
    const prevGoal = useSystem.getState().telemetry?.robots[robot]?.nav?.goal ?? null;
    await this.manual('goal', robot, pose);
    this.manualGoals.set(robot, { pose, sentAt: Date.now(), prevGoal, ours: null });
  }
  async cancelNavGoal(robot: string) {
    await this.manual('cancel_goal', robot);
    this.manualGoals.delete(robot);
  }

  // ── software E-STOP: RMF interrupt + commission off + Nav2 cancel (server/fleet_bridge.py) ──
  private globalEstop = false;
  private async estopCall(path: string, robots: string[]) {
    try {
      const r = await systemCall<{ text: string }>(path, { robots });
      this.sink?.event({ level: path.endsWith('release') ? 'info' : 'warn', message: r.text, at: Date.now() });
    } catch (e) {
      this.sink?.event({ level: 'err', message: `E-STOP: ${(e as Error).message}`, at: Date.now() });
    }
  }
  estop(robot: string) {
    return this.estopCall('estop', [robot]);
  }
  releaseEstop(robot: string) {
    return this.estopCall('estop/release', [robot]);
  }
  async estopAll() {
    this.globalEstop = true;
    this.sink?.setFleet({ estop: true });
    await this.estopCall('estop', []);
  }
  async releaseAll() {
    this.globalEstop = false;
    this.sink?.setFleet({ estop: false });
    await this.estopCall('estop/release', []);
  }
}

// ── helpers ─────────────────────────────────────────────────────────────

const TERMINAL = new Set<Task['status']>([T.COMPLETED, T.FAILED, T.CANCELLED]);

const isTerminal = (r: RmfTaskRecord) =>
  ['completed', 'failed', 'error', 'canceled', 'killed'].includes(r.state?.status ?? '') ||
  ['failed_to_assign', 'canceled_in_flight'].includes(r.dispatch?.status ?? '') ||
  r.response?.success === false;

function distToSegment(p: Point, a: Point, b: Point) {
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const L = dx * dx + dy * dy;
  const k = L ? Math.max(0, Math.min(1, ((p.x - a.x) * dx + (p.y - a.y) * dy) / L)) : 0;
  return Math.hypot(p.x - (a.x + k * dx), p.y - (a.y + k * dy));
}

/** Where the task is in the RMF flow: dispatcher answer → auction → award → robot queue → execution. */
function taskStatus(r: RmfTaskRecord, now: number): { status: Task['status']; note: string } {
  const s = r.state?.status;
  const who = r.assigned?.robot ?? r.dispatch?.robot;
  // the bridge closes a task the restarted RMF dispatcher no longer knows (dispatch status 'lost')
  // ... and one its restarted fleet adapter dropped (lost_reason, 2026-12-13)
  if ((r.dispatch?.status as string) === 'lost') return { status: T.CANCELLED, note: r.lost_reason ?? 'lost: RMF task dispatcher restarted' };
  if (s === 'completed') return { status: T.COMPLETED, note: '' };
  if (s === 'failed' || s === 'error')
    return { status: T.FAILED, note: who ? r.state?.detail || `failed on ${who}` : r.dispatch?.errors.join('; ') || 'no fleet could take it' };
  if (s === 'canceled' || s === 'killed') return { status: T.CANCELLED, note: s === 'killed' ? 'killed' : 'cancelled' };
  if (s === 'underway') return { status: T.EXECUTING, note: r.waiting ? `waiting for traffic: ${r.waiting.join(', ')}` : '' };
  if (s) return { status: T.DISPATCHED, note: `${s} on ${who ?? 'robot'}` };
  const d = r.dispatch?.status;
  if (d === 'failed_to_assign') return { status: T.FAILED, note: r.dispatch!.errors.join('; ') || 'no fleet could take it' };
  if (d === 'canceled_in_flight') return { status: T.CANCELLED, note: 'cancelled during the auction' };
  if (d === 'dispatched') return { status: T.DISPATCHED, note: '' };
  if (d === 'selected') return { status: T.AWARDED, note: '' };
  if (r.response && !r.response.success) return { status: T.FAILED, note: `rejected: ${r.response.errors.join('; ') || 'by the dispatcher'}` };
  if (r.times.auction) return { status: T.BIDDING, note: '' };
  if (r.response) return { status: T.ALLOCATING, note: '' };
  if (r.times.lost) return { status: T.FAILED, note: 'never reached the RMF dispatcher (no answer after 3 attempts) — is it running?' };
  if (now - r.created > NO_ANSWER_MS) return { status: T.QUEUED, note: 'no answer from the RMF dispatcher yet — resending' };
  return { status: T.CREATED, note: '' };
}

function taskLabel(r: RmfTaskRecord) {
  const n = r.task_id?.match(/(\d+)$/)?.[1];
  if (n) return `#${n}`;
  return r.request_id?.match(/^wms_([A-Za-z0-9]+)_/)?.[1] ?? r.key.slice(0, 12);
}

function connection(link: 'connecting' | 'up' | 'down', tel: Telemetry | null, rmf: RmfSnapshot | null, system: SystemSnapshot | null) {
  if (link === 'down') return { source: 'live', status: 'disconnected' as const, detail: 'Control server not reachable — on the laptop: npm run control' };
  if (!tel) return { source: 'live', status: 'connecting' as const, detail: 'Waiting for robot telemetry…' };
  if (tel.bridge !== 'up') {
    if (system?.mode && system.mode !== 'vda' && !system.laptopRouter)
      return { source: 'live', status: 'connecting' as const, detail: 'Laptop Zenoh router is down — start the fleet or use Fleet Control to start the router' };
    if (tel.bridge === 'starting') return { source: 'live', status: 'connecting' as const, detail: 'Dashboard fleet bridge is starting…' };
    return { source: 'live', status: 'disconnected' as const, detail: 'Fleet bridge down (restarting)' };
  }
  const n = Object.values(tel.robots).filter(r => r.online).length;
  const fleets = Object.values(rmf?.fleets ?? {}).filter(f => f.alive).length;
  return {
    source: 'live',
    status: 'connected' as const,
    detail: `Live over Zenoh · ${n}/${Object.keys(tel.robots).length} robots online · RMF: ${fleets}/${FLEETS.length} fleet adapters`,
  };
}

function topics(spec: RobotSpec, t: RobotTelemetry | undefined): TopicSample[] {
  const ns = `/${spec.id}`;
  const hz = (k: keyof RobotTelemetry['topics']) => t?.topics[k] ?? 0;
  const o = t?.odom;
  const b = t?.battery;
  return [
    { name: `${ns}/odom`, type: 'nav_msgs/Odometry', hz: hz('odom'), value: o ? `${o.v.toFixed(2)} m/s · ${o.w.toFixed(2)} rad/s` : '—' },
    { name: `${ns}/scan`, type: 'sensor_msgs/LaserScan', hz: hz('scan'), value: hz('scan') ? 'lidar' : '—' },
    { name: spec.battery.topic, type: spec.battery.type, hz: hz('battery'), value: b ? `${b.volts.toFixed(2)} V` : '—' },
  ];
}

const fmtAgo = (s: number) => (s < 90 ? `${Math.round(s)} s` : s < 5400 ? `${Math.round(s / 60)} min` : `${Math.round(s / 3600)} h`);
