import type { Amr, FleetEvent, FleetState, Pose, SiteMap, Task, TaskSpec } from '../core/models';

/** Adapter → UI. The only write path for backend data into the dashboard's state. */
export interface FleetSink {
  setMap(map: SiteMap): void;
  upsertAmrs(amrs: Amr[]): void;
  upsertTask(task: Task): void;
  setFleet(patch: Partial<FleetState>): void;
  event(e: FleetEvent): void;
}

/**
 * Boundary between the dashboard and a fleet backend. Replacing the mock simulator with an
 * Open-RMF / ROS 2 backed implementation (via rosbridge, see docs/RMF_INTEGRATION.md) needs no UI changes.
 * Map data must be in metres with y pointing down: a ROS map frame is y-up, so a real adapter
 * flips y and negates yaw before calling the sink.
 */
export interface FleetAdapter {
  /** estop: false hides the E-STOP buttons (no stop path wired up for this backend). */
  readonly capabilities: { demoTraffic?: boolean; devTools?: boolean; estop?: boolean };
  connect(sink: FleetSink): void;
  disconnect(): void;
  submitTask(spec: TaskSpec): string | Promise<string>;
  /** Several independent tasks in one go (one RMF request each, like wms_v2.py). Returns their ids. */
  submitTasks?(specs: TaskSpec[], origin: 'operator' | 'demo'): Promise<string[]>;
  /** Cancels one task. */
  cancelTask?(taskId: string): void | Promise<void>;
  estop(amrId: string): void | Promise<void>;
  releaseEstop(amrId: string): void | Promise<void>;
  estopAll(): void | Promise<void>;
  releaseAll(): void | Promise<void>;
  cancelAllTasks(): void | Promise<void>;
  sendAllHome(): void | Promise<void>;
  setDemoTraffic?(on: boolean): void;

  // Developer overrides (RViz-style). Poses are in the dashboard frame; the adapter converts.
  /** Sends a Nav2 goal directly (`/<robot>/goal_pose`), bypassing RMF. Puts the robot in manual control. */
  sendNavGoal?(amrId: string, pose: Pose): void | Promise<void>;
  /** Cancels the robot's active Nav2 goal. */
  cancelNavGoal?(amrId: string): void | Promise<void>;
  /** Re-localizes the robot (`/<robot>/initialpose`). */
  setInitialPose?(amrId: string, pose: Pose): void | Promise<void>;
  /** Hands a manually controlled robot back to RMF. */
  releaseManual?(amrId: string): void | Promise<void>;
}
