import { polylineLength, routePoints } from '../../core/graph';
import { nodeLabel } from '../../core/models';
import { fleetSink } from '../../state/fleetStore';
import { useAdapter, useGraph } from '../../state/hooks';
import { useUi } from '../../state/uiStore';
import { useConfirm } from '../common/Confirm';

export function usePatrolLength() {
  const graph = useGraph();
  return (ids: string[]) => {
    if (!graph || !ids.length) return null;
    const pts = routePoints(graph, ids);
    return pts ? polylineLength(pts) : null;
  };
}

/** Shows the Task Preview dialog for the current draft and submits it on confirm. */
export function useTaskPreview() {
  const adapter = useAdapter();
  const confirm = useConfirm();
  const graph = useGraph();
  const patrolLength = usePatrolLength();

  return async (): Promise<boolean> => {
    const ids = useUi.getState().draft;
    if (!ids.length) return false;
    const name = (id: string) => {
      const n = graph?.nodes.get(id);
      return n ? nodeLabel(n) : id;
    };
    const len = patrolLength(ids);
    const ok = await confirm({
      title: 'Task preview',
      confirmLabel: 'Create task',
      body: (
        <dl className="preview">
          <dt>Type</dt>
          <dd>Patrol</dd>
          <dt>Waypoints</dt>
          <dd>{ids.map(name).join(' → ')}</dd>
          <dt>Stops</dt>
          <dd>{ids.length}</dd>
          <dt>Patrol length</dt>
          <dd>{len ? `≈ ${len.toFixed(1)} m between stops` : 'Single stop'}</dd>
          <dt>Dispatch</dt>
          <dd>RMF fleet auction · lowest cost wins</dd>
        </dl>
      ),
    });
    if (!ok) return false;
    try {
      const id = await adapter.submitTask({ type: 'patrol', nodeIds: ids });
      const ui = useUi.getState();
      ui.setComposerOpen(false);
      ui.setFocusedTask(id);
      return true;
    } catch (err) {
      fleetSink.event({ level: 'err', message: `Task not created: ${err instanceof Error ? err.message : String(err)}`, at: Date.now() });
      return false;
    }
  };
}
