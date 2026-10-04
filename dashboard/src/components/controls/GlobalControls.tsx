import { House, OctagonX, XCircle } from 'lucide-react';
import { isStopped } from '../../core/models';
import { useFleet } from '../../state/fleetStore';
import { useActiveTasks, useAdapter, useAmrList } from '../../state/hooks';
import { useConfirm } from '../common/Confirm';

const plural = (n: number, word: string) => `${n} ${word}${n === 1 ? '' : 's'}`;

export function GlobalActions() {
  const adapter = useAdapter();
  const confirm = useConfirm();
  const fleet = useFleet(s => s.fleet);
  const amrs = useAmrList();
  const active = useActiveTasks();

  const cancelAll = async () => {
    const ok = await confirm({
      title: 'Cancel all tasks?',
      danger: true,
      confirmLabel: 'Cancel tasks',
      cancelLabel: 'Keep tasks',
      body: (
        <>
          <p className="modal-lead">All {plural(active.length, 'active task')} will be cancelled.</p>
          <p>Robots stop their current route and return to their docks. Tasks still in bidding are withdrawn.</p>
        </>
      ),
    });
    if (ok) await adapter.cancelAllTasks();
  };

  const sendHome = async () => {
    const stopped = amrs.filter(isStopped).map(a => a.name);
    const ok = await confirm({
      title: 'Send all robots to their docks?',
      confirmLabel: 'Send to docks',
      body: (
        <>
          <p className="modal-lead">Every robot returns to its own dock and starts charging.</p>
          {active.length > 0 && <p>{plural(active.length, 'active task')} will be cancelled.</p>}
          {fleet.demoTraffic && <p>Demo traffic will be paused.</p>}
          {stopped.length > 0 && <p className="warn-text">Not moving (E-STOP): {stopped.join(', ')}</p>}
        </>
      ),
    });
    if (ok) await adapter.sendAllHome();
  };

  const globalEstop = async () => {
    if (fleet.estop) {
      const ok = await confirm({
        title: 'Release global E-STOP?',
        confirmLabel: 'Release',
        body: (
          <>
            <p className="modal-lead">Robots resume their paused tasks.</p>
            <p>Robots with their own E-STOP stay stopped until released individually.</p>
          </>
        ),
      });
      if (ok) await adapter.releaseAll();
      return;
    }
    const ok = await confirm({
      title: 'Emergency stop all robots?',
      danger: true,
      confirmLabel: 'Stop all robots',
      body: (
        <>
          <p className="modal-lead">This stops all active robots immediately.</p>
          <p>Tasks in progress are paused and new allocations are held until the E-STOP is released.</p>
        </>
      ),
    });
    if (ok) await adapter.estopAll();
  };

  return (
    <div className="global-actions">
      <button className="btn btn-ghost" onClick={cancelAll} disabled={!active.length} title="Cancel every active task">
        <XCircle size={16} /> Cancel all
        {active.length > 0 && <span className="count">{active.length}</span>}
      </button>
      <button className="btn btn-ghost" onClick={sendHome} title="Send every robot to its dock">
        <House size={16} /> All to docks
      </button>
      {adapter.capabilities.estop !== false && (
      <button
        className={`btn-estop-global${fleet.estop ? ' is-release' : ''}`}
        onClick={globalEstop}
        title={fleet.estop ? 'Release the fleet-wide emergency stop' : 'Stop every robot immediately'}
      >
        <OctagonX size={18} />
        {fleet.estop ? 'Release E-STOP' : 'Global E-STOP'}
      </button>
      )}
    </div>
  );
}
