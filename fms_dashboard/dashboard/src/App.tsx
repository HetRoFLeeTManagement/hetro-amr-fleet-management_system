import { useEffect } from 'react';
import type { FleetAdapter } from './adapters/FleetAdapter';
import { ConfirmProvider } from './components/common/Confirm';
import { FleetPanel } from './components/fleet/FleetPanel';
import { Header } from './components/Header';
import { GlobalMap } from './components/map/GlobalMap';
import { TasksPanel } from './components/tasks/TasksPanel';
import { DevPanel } from './components/dev/DevPanel';
import { SystemPanel } from './components/system/SystemPanel';
import { FleetDialog } from './components/system/FleetDialog';
import { Terminals } from './components/system/Terminals';
import { useUi } from './state/uiStore';
import { fleetSink } from './state/fleetStore';
import { AdapterContext } from './state/hooks';

export function App({ adapter }: { adapter: FleetAdapter }) {
  const devOpen = useUi(s => s.devOpen);
  const systemOpen = useUi(s => s.systemOpen);
  const fleetDialog = useUi(s => s.fleetDialog);
  const setFleetDialog = useUi(s => s.setFleetDialog);
  const terminalsOpen = useUi(s => s.terminalsOpen);
  const setTerminalsOpen = useUi(s => s.setTerminalsOpen);
  useEffect(() => {
    adapter.connect(fleetSink);
    return () => adapter.disconnect();
  }, [adapter]);

  return (
    <AdapterContext.Provider value={adapter}>
      <ConfirmProvider>
        <div className="app">
          <Header />
          <FleetPanel />
          <GlobalMap />
          {systemOpen ? <SystemPanel /> : devOpen ? <DevPanel /> : <TasksPanel />}
          {fleetDialog && <FleetDialog onClose={() => setFleetDialog(false)} />}
          {terminalsOpen && <Terminals onClose={() => setTerminalsOpen(false)} />}
        </div>
      </ConfirmProvider>
    </AdapterContext.Provider>
  );
}
