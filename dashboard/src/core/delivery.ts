/**
 * Delivery phases (2026-12-01), as fleet_bridge.py derives them from the RMF task state:
 * go to the pick-up -> load -> carry -> unload at the drop-off -> delivered.
 * 2026-12-14 shelf integration: on limo2 a load is shelf_pick (AprilTag dock under the shelf + jack UP, 20-60 s)
 * and an unload is shelf_drop (jack DOWN + reverse out 0.65 m, ~20 s).
 */
export type DeliveryStage = 'to_pickup' | 'loading' | 'carrying' | 'unloading' | 'delivered' | 'load_failed' | 'unload_failed';

const TEXT: Record<DeliveryStage, { text: string; tone: string }> = {
  to_pickup: { text: 'Going to pick-up {pick}', tone: 'info' },
  loading: { text: 'Loading at {pick} · docking under the shelf + jack UP', tone: 'warn' },
  carrying: { text: 'Carrying the shelf to {drop} · jack UP', tone: 'info' },
  unloading: { text: 'Unloading at {drop} · jack DOWN + reversing out', tone: 'warn' },
  delivered: { text: 'Delivered at {drop}', tone: 'ok' },
  load_failed: { text: 'Load failed at {pick} · shelf pick did not finish', tone: 'err' },
  unload_failed: { text: 'Unload failed at {drop} · shelf drop did not finish', tone: 'err' },
};

/**
 * A load/unload that runs longer than this has failed or timed out and the limo2 adapter's payload_handler is
 * HOLDING the task (on_failure: hold): RMF still shows it as loading/unloading, but the robot will not move again
 * until an operator acts. = adapter timeout_s 220 s + margin (worst-case shelf pick ~180 s).
 */
const HELD_AFTER_MS = 230_000;
const HELD_TEXT =
  'HELD at {place} · {what} failed or timed out. Check /limo2/shelf_ops/state on the robot (RUNNING → call ' +
  'shelf_stop), move it clear of the shelf legs, re-set its pose if moved, then cancel this task';

/**
 * Label for a delivery stage; places = [pick-up, drop-off] as shown to the operator. null if no stage.
 * times = the task's first-reached time per stage (fleet_bridge.py, ms since epoch), used to spot a held load/unload.
 */
export function deliveryStageText(
  stage: string | null | undefined,
  places: string[],
  times?: Record<string, number>,
  nowMs: number = Date.now(),
): { text: string; tone: string } | null {
  const t = stage ? TEXT[stage as DeliveryStage] : undefined;
  if (!t) return null;
  const pick = places[0] ?? '?';
  const drop = places[1] ?? '?';
  const since = stage === 'loading' || stage === 'unloading' ? times?.[`delivery_${stage}`] : undefined;
  if (since != null && nowMs - since > HELD_AFTER_MS) {
    const load = stage === 'loading';
    return { text: HELD_TEXT.replace('{place}', load ? pick : drop).replace('{what}', load ? 'shelf pick' : 'shelf drop'), tone: 'err' };
  }
  return { text: t.text.replace('{pick}', pick).replace('{drop}', drop), tone: t.tone };
}
