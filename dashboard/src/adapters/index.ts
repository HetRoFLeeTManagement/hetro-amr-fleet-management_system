import type { FleetAdapter } from './FleetAdapter';
import { MockFleetAdapter } from './mock/MockFleetAdapter';

// Register real backends here (e.g. `rmf: () => new RmfWebSocketAdapter(url)`) and pick one with
// `?source=<name>` in the URL. Everything above the adapter is backend-agnostic.
const ADAPTERS: Record<string, (params: URLSearchParams) => FleetAdapter> = {
  mock: params =>
    new MockFleetAdapter({
      seed: Number(params.get('seed') ?? 42),
      demoTraffic: params.get('demo') !== '0',
      speed: Number(params.get('speed') ?? 2),
    }),
};

export function createAdapter(params = new URLSearchParams(location.search)): FleetAdapter {
  const factory = ADAPTERS[params.get('source') ?? 'mock'] ?? ADAPTERS.mock;
  return factory(params);
}
