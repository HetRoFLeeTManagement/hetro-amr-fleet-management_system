import { Check, Loader2, X } from 'lucide-react';
import type { StageName, StageState } from '../../state/systemStore';

const LABEL: Record<StageName, string> = { clock: 'Clock', router: 'Router', bringup: 'Bringup', nav: 'Nav2', watchdog: 'Watchdog' };
const TITLE: Record<StageName, string> = {
  clock: 'NTP offset to the laptop < 400 ms',
  router: "Robot's own Zenoh router, linked to the laptop router",
  bringup: 'Drivers: base, lidar, IMU, EKF',
  nav: 'Nav2 + AMCL: "Managed nodes are active"',
  watchdog: 'RMF watchdog: halts the robot if the fleet adapter heartbeat stops',
};

function StageIcon({ s }: { s: StageState }) {
  if (s === 'ok') return <Check size={12} strokeWidth={3} />;
  if (s === 'fail') return <X size={12} strokeWidth={3} />;
  if (s === 'running') return <Loader2 size={12} className="spin" />;
  return null;
}

/** Clock → Router → Bringup → Nav2 → Watchdog, as Fleet_Zenoh.sh start reports them. */
export function StageTrack({ robot, stages, states }: { robot: string; stages: StageName[]; states: Record<StageName, StageState> }) {
  return (
    <ol className="stages" aria-label={`${robot} startup stages`}>
      {stages.map(s => (
        <li key={s} className="stage" data-state={states[s]} title={TITLE[s]}>
          <span className="stage-dot">
            <StageIcon s={states[s]} />
          </span>
          <span className="stage-label">{LABEL[s]}</span>
        </li>
      ))}
    </ol>
  );
}
