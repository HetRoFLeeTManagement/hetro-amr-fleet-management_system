// 2026-12-13 TEMPORARY: Map 1 / Map 2 switch. Map 2 = the new "momap" hall (Nav2 map + RMF nav graph, limo1 only).
// The control server keeps the choice (dashboard_data/site.json) and uses it for the robot launcher
// (Fleet_Zenoh_map2.sh) and the RMF adapter (~/ros2_fleet/map2_tmp); the page shows the matching map (/site or /site/map2).
import { useEffect } from 'react';
import type { EventLevel } from '../../core/models';
import { fleetSink } from '../../state/fleetStore';
import { systemCall, useSystem } from '../../state/systemStore';
import { SITE_KEY, currentSite, type SiteId } from '../../adapters/mock/MockFleetAdapter';

const toast = (level: EventLevel, message: string) => fleetSink.event({ level, message, at: Date.now() });
const LABEL: Record<SiteId, string> = { map1: 'Map 1', map2: 'Map 2' };
const HINT: Record<SiteId, string> = {
  map1: 'CAAR Lab hall: the normal map and nav graph, all robots',
  map2: 'New momap hall (temporary): Nav2 map + RMF nav graph; docks charger_1..5 = limo1, limo2, hiwonder1, hiwonder2, turtlebot1',
};

export function SiteSwitch() {
  const snap = useSystem(s => s.snap);
  const link = useSystem(s => s.link);
  const shown = currentSite();
  const server = snap?.site;

  // keep the page on the map the launcher/adapters use (another browser may have switched it)
  useEffect(() => {
    if (server && server !== shown) {
      localStorage.setItem(SITE_KEY, server);
      location.reload();
    }
  }, [server, shown]);

  const choose = async (to: SiteId) => {
    if (to === shown) return;
    try {
      await systemCall('site', { site: to });
      localStorage.setItem(SITE_KEY, to);
      location.reload();
    } catch (e) {
      toast('err', `Cannot switch to ${LABEL[to]}: ${(e as Error).message}`);
    }
  };

  return (
    <div className="mode-switch">
      <div className="mode-seg" role="radiogroup" aria-label="Site map">
        {(['map1', 'map2'] as SiteId[]).map(m => (
          <button
            key={m}
            role="radio"
            aria-checked={shown === m}
            className="mode-btn"
            data-active={shown === m || undefined}
            disabled={!snap || link !== 'up'}
            onClick={() => choose(m)}
            title={`${HINT[m]}${shown === m ? ' (active)' : ' - stop Open-RMF first'}`}
          >
            {LABEL[m]}
          </button>
        ))}
      </div>
      <span className="mode-sub">map</span>
    </div>
  );
}
