import { createContext, useContext, useMemo } from 'react';
import { useShallow } from 'zustand/react/shallow';
import type { FleetAdapter } from '../adapters/FleetAdapter';
import { buildGraph } from '../core/graph';
import { isActiveTask, nodeLabel, type Amr, type Task } from '../core/models';
import { useFleet } from './fleetStore';

export const AdapterContext = createContext<FleetAdapter | null>(null);

export function useAdapter(): FleetAdapter {
  const adapter = useContext(AdapterContext);
  if (!adapter) throw new Error('useAdapter must be used inside <AdapterContext.Provider>');
  return adapter;
}

export function useGraph() {
  const map = useFleet(s => s.map);
  return useMemo(() => (map ? buildGraph(map) : null), [map]);
}

export function useNodeName() {
  const graph = useGraph();
  return (id: string) => {
    const n = graph?.nodes.get(id);
    return n ? nodeLabel(n) : id;
  };
}

export const useAmr = (id: string): Amr | undefined => useFleet(s => s.amrs[id]);

export function useAmrList(): Amr[] {
  return useFleet(useShallow(s => s.amrIds.map(id => s.amrs[id])));
}

export function useActiveTasks(): Task[] {
  return useFleet(useShallow(s => Object.values(s.tasks).filter(isActiveTask)));
}
