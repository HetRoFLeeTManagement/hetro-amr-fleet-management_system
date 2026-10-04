import type { FleetAdapter } from './FleetAdapter';
import { MockFleetAdapter } from './mock/MockFleetAdapter';
import { LiveFleetAdapter } from './live/LiveFleetAdapter';

// Register real backends here (e.g. `rmf: () => new RmfWebSocketAdapter(url)`) and pick one with
// `?source=<name>` in the URL. Everything above the adapter is backend-agnostic.
// Default is the live fleet (robot topics via the control server); the simulator only runs on request
// (`?source=mock`, the Demo button).
const ADAPTERS: Record<string, (params: URLSearchParams) => FleetAdapter> = {
  live: () => new LiveFleetAdapter(),
  mock: params =>
    new MockFleetAdapter({
      seed: Number(params.get('seed') ?? 42),
      demoTraffic: params.get('demo') !== '0',
      speed: Number(params.get('speed') ?? 2),
    }),
};

export function createAdapter(params = new URLSearchParams(location.search)): FleetAdapter {
  const factory = ADAPTERS[params.get('source') ?? 'live'] ?? ADAPTERS.live;
  return factory(params);
}

export const isDemo = (params = new URLSearchParams(location.search)) => params.get('source') === 'mock';

/** Switches between the simulator and the live view by reloading with the right `?source=`. */
export function setDemo(on: boolean) {
  const url = new URL(location.href);
  if (on) url.searchParams.set('source', 'mock');
  else url.searchParams.delete('source');
  location.assign(url);
}
