import { memo } from 'react';
import { useShallow } from 'zustand/react/shallow';
import type { Pose } from '../../core/models';
import { useFleet } from '../../state/fleetStore';
import { useUi } from '../../state/uiStore';

const RAD2DEG = 180 / Math.PI;
/** Matches the covariance the pose estimate is published with (σxy 0.5 m). */
const POSE_SIGMA = 0.5;

function PoseArrow({ pose, className, label, color }: { pose: Pose; className: string; label?: string; color?: string }) {
  return (
    <g
      className={`pose-arrow ${className}`}
      transform={`translate(${pose.x} ${pose.y})`}
      style={color ? { ['--amr' as string]: color } : undefined}
    >
      {className === 'draft-pose' && <circle className="pose-sigma" r={POSE_SIGMA} />}
      <g transform={`rotate(${pose.yaw * RAD2DEG})`}>
        <line className="pose-shaft" x1={0} y1={0} x2={0.5} y2={0} />
        <path className="pose-head" d="M0.62 0 L0.44 -0.09 L0.44 0.09 Z" />
      </g>
      <circle className="pose-base" r={0.07} />
      {label && (
        <text className="pose-label" y={-0.22}>
          {label}
        </text>
      )}
    </g>
  );
}

export const DevLayer = memo(function DevLayer() {
  const goals = useFleet(
    useShallow(s => s.amrIds.flatMap(id => (s.amrs[id].navGoal ? [{ id, color: s.amrs[id].color, goal: s.amrs[id].navGoal! }] : []))),
  );
  const devOpen = useUi(s => s.devOpen);
  const draft = useUi(s => s.devDraft);
  const tool = useUi(s => s.devTool);
  return (
    <g className="layer-dev">
      {goals.map(g => (
        <PoseArrow key={g.id} pose={g.goal} className="manual-goal" color={g.color} label={`${g.id} goal`} />
      ))}
      {devOpen && draft && (
        <PoseArrow pose={draft} className={tool === 'goal' ? 'draft-goal' : 'draft-pose'} label={tool === 'goal' ? 'Nav goal' : 'Pose estimate'} />
      )}
    </g>
  );
});
