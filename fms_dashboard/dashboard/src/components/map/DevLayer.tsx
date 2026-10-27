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
        <line className="pose-shaft" x1={0} y1={0} x2={0.72} y2={0} />
        <path className="pose-head" d="M0.9 0 L0.66 -0.13 L0.66 0.13 Z" />
      </g>
      <circle className="pose-base" r={0.09} />
      {label && (
        <text className="pose-label" y={-0.26}>
          {label}
        </text>
      )}
    </g>
  );
}

export const DevLayer = memo(function DevLayer() {
  // Selectors must return stable references (store values), never freshly built objects.
  const ids = useFleet(s => s.amrIds);
  const navGoals = useFleet(useShallow(s => s.amrIds.map(id => s.amrs[id].navGoal)));
  const colors = useFleet(useShallow(s => s.amrIds.map(id => s.amrs[id].color)));
  const goals = ids.flatMap((id, i) => (navGoals[i] ? [{ id, color: colors[i], goal: navGoals[i]! }] : []));
  const devOpen = useUi(s => s.devOpen);
  const manual = useUi(s => s.manual);
  const draft = useUi(s => s.devDraft);
  const tool = useUi(s => s.devTool);
  return (
    <g className="layer-dev">
      {goals.map(g => (
        <PoseArrow key={g.id} pose={g.goal} className="manual-goal" color={g.color} label={`${g.id} goal`} />
      ))}
      {(devOpen || manual) && draft && (
        <PoseArrow
          pose={draft}
          className={tool === 'goal' ? 'draft-goal' : 'draft-pose'}
          label={`${manual ? `${manual.robot} · ` : ''}${tool === 'goal' ? 'Nav goal' : 'Pose estimate'}`}
        />
      )}
    </g>
  );
});
