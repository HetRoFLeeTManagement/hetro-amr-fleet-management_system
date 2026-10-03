import { useEffect } from 'react';
import type { FleetAdapter } from './adapters/FleetAdapter';
import { ConfirmProvider } from './components/common/Confirm';
import { FleetPanel } from './components/fleet/FleetPanel';
import { Header } from './components/Header';
import { GlobalMap } from './components/map/GlobalMap';
import { TasksPanel } from './components/tasks/TasksPanel';
import { DevPanel } from './components/dev/DevPanel';
import { useUi } from './state/uiStore';
import { fleetSink } from './state/fleetStore';
import { AdapterContext } from './state/hooks';

export function App({ adapter }: { adapter: FleetAdapter }) {
  const devOpen = useUi(s => s.devOpen);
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
          {devOpen ? <DevPanel /> : <TasksPanel />}
        </div>
      </ConfirmProvider>
    </AdapterContext.Provider>
  );
}
