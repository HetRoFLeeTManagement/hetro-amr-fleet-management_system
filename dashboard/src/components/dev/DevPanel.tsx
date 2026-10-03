import { Crosshair, LocateFixed, Navigation, PenLine, RotateCcw } from 'lucide-react';
import { useEffect, useState } from 'react';
import { fromRosPose, toRosPose, type Pose } from '../../core/models';
import { occupancyAt } from '../../core/site';
import { useFleet } from '../../state/fleetStore';
import { useAdapter, useAmr, useAmrList } from '../../state/hooks';
import { useUi } from '../../state/uiStore';
import { useConfirm } from '../common/Confirm';
import { StatusPill } from '../common/StatusPill';
import { effectiveStatus } from '../../core/models';

const deg = (rad: number) => Math.round((rad * 180) / Math.PI);
const fmt = (v: number) => v.toFixed(2);

function poseFromFields(x: string, y: string, yaw: string): Pose | null {
  const nums = [x, y, yaw].map(v => (v.trim() === '' ? NaN : Number(v)));
  if (!nums.every(Number.isFinite)) return null;
  return fromRosPose({ x: nums[0], y: nums[1], yaw: (nums[2] * Math.PI) / 180 });
}

export function DevPanel() {
  const adapter = useAdapter();
  const confirm = useConfirm();
  const amrs = useAmrList();
  const ui = useUi.getState();
  const devRobot = useUi(s => s.devRobot);
  const tool = useUi(s => s.devTool);
  const drawing = useUi(s => s.devDrawing);
  const draft = useUi(s => s.devDraft);
  const grid = useFleet(s => s.map?.occupancy ?? null);
  const robot = useAmr(devRobot ?? amrs[0]?.id ?? '');
  const task = useFleet(s => (robot?.taskId ? s.tasks[robot.taskId] : undefined));
  const id = robot?.id ?? '';

  const [fx, setFx] = useState('');
  const [fy, setFy] = useState('');
  const [fyaw, setFyaw] = useState('');

  // A pose drawn on the map fills the fields (typing updates the map arrow, not the other way round).
  useEffect(() => {
    if (!draft || draft.src !== 'map') return;
    const ros = toRosPose(draft);
    setFx(fmt(ros.x));
    setFy(fmt(ros.y));
    setFyaw(String(deg(ros.yaw)));
  }, [draft]);

  const onField = (setter: (v: string) => void, which: 0 | 1 | 2) => (v: string) => {
    setter(v);
    const vals = [fx, fy, fyaw];
    vals[which] = v;
    const pose = poseFromFields(vals[0], vals[1], vals[2]);
    ui.setDevDraft(pose ? { ...pose, src: 'form' } : null);
  };

  const clear = () => {
    setFx('');
    setFy('');
    setFyaw('');
    ui.setDevDraft(null);
  };

  const useCurrent = () => {
    if (!robot) return;
    ui.setDevDraft({ ...robot.pose, src: 'map' });
  };

  const occ = draft && grid ? occupancyAt(grid, draft.x, draft.y) : 0;
  const blocked = !!draft && occ !== 0;

  const send = async () => {
    if (!draft || !robot) return;
    const pose: Pose = { x: draft.x, y: draft.y, yaw: draft.yaw };
    if (tool === 'goal') {
      if (task) {
        const ok = await confirm({
          title: `Override ${robot.name}?`,
          confirmLabel: 'Send goal',
          danger: true,
          body: (
            <>
              <p className="modal-lead">
                {robot.name} is working on {task.label}. Sending a manual goal cancels that task.
              </p>
              <p>The robot stays under manual control until you return it to RMF.</p>
            </>
          ),
        });
        if (!ok) return;
      }
      await adapter.sendNavGoal?.(id, pose);
    } else {
      await adapter.setInitialPose?.(id, pose);
    }
    clear();
  };

  const ros = robot ? toRosPose(robot.pose) : null;
  const goal = robot?.navGoal ? toRosPose(robot.navGoal) : null;

  return (
    <aside className="panel right" aria-label="Developer settings">
      <div className="panel-head">
        <h2>Developer</h2>
        <span className="muted">manual override</span>
        <button className="btn btn-sm head-actions" onClick={() => ui.setDevOpen(false)}>
          Back to tasks
        </button>
      </div>
      <div className="panel-scroll dev">
        <div className="note" data-tone="warn">
          Nav goals go straight to Nav2 and bypass RMF. The robot leaves fleet bidding until you return it to RMF.
        </div>

        <section className="dev-section">
          <div className="dev-label">Robot</div>
          <div className="chips">
            {amrs.map(a => (
              <button
                key={a.id}
                className="chip robot-chip"
                aria-selected={a.id === id}
                style={{ ['--amr' as string]: a.color }}
                onClick={() => ui.setDevRobot(a.id)}
              >
                <span className="robot-dot" />
                {a.name}
              </button>
            ))}
          </div>
          {robot && ros && (
            <dl className="facts">
              <dt>Status</dt>
              <dd>
                <StatusPill status={effectiveStatus(robot)} />
              </dd>
              <dt>Control</dt>
              <dd>{robot.control === 'manual' ? 'Manual override' : 'RMF'}</dd>
              <dt>Pose</dt>
              <dd>
                {fmt(ros.x)}, {fmt(ros.y)} m · {deg(ros.yaw)}°
              </dd>
              {goal && (
                <>
                  <dt>Nav goal</dt>
                  <dd>
                    {fmt(goal.x)}, {fmt(goal.y)} m · {deg(goal.yaw)}°
                  </dd>
                </>
              )}
            </dl>
          )}
          {robot?.control === 'manual' && (
            <div className="composer-actions">
              <button className="btn" disabled={!robot.navGoal} onClick={() => adapter.cancelNavGoal?.(id)}>
                Cancel Nav2 goal
              </button>
              <button className="btn" onClick={() => adapter.releaseManual?.(id)}>
                <RotateCcw size={15} /> Return to RMF
              </button>
            </div>
          )}
        </section>

        <section className="dev-section">
          <div className="seg" role="tablist" aria-label="Tool">
            <button className="seg-btn" role="tab" aria-selected={tool === 'goal'} onClick={() => ui.setDevTool('goal')}>
              <Navigation size={14} /> Nav goal
            </button>
            <button className="seg-btn" role="tab" aria-selected={tool === 'pose'} onClick={() => ui.setDevTool('pose')}>
              <LocateFixed size={14} /> Pose estimate
            </button>
          </div>
          <p className="hint">
            {tool === 'goal'
              ? 'Where the robot should drive to, and which way it should face on arrival.'
              : 'Where the robot really is. Use it when AMCL is lost, like RViz “2D Pose Estimate”.'}
          </p>
          <button className={`btn draw-btn${drawing ? ' active' : ''}`} aria-pressed={drawing} onClick={() => ui.setDevDrawing(!drawing)}>
            <PenLine size={15} /> {drawing ? 'Drawing on map… (Esc to cancel)' : 'Draw on map'}
          </button>
          <div className="dev-fields">
            <label>
              x (m)
              <input value={fx} onChange={e => onField(setFx, 0)(e.target.value)} inputMode="decimal" placeholder="0.00" />
            </label>
            <label>
              y (m)
              <input value={fy} onChange={e => onField(setFy, 1)(e.target.value)} inputMode="decimal" placeholder="0.00" />
            </label>
            <label>
              yaw (°)
              <input value={fyaw} onChange={e => onField(setFyaw, 2)(e.target.value)} inputMode="decimal" placeholder="0" />
            </label>
          </div>
          {blocked && (
            <div className="note" data-tone="err">
              {occ < 0 ? 'Target is in unmapped space.' : 'Target is inside an obstacle.'} Nav2 will reject {tool === 'goal' ? 'this goal' : 'a robot here'}.
            </div>
          )}
          <p className="topic-line">
            Publishes <code>/{id}/{tool === 'goal' ? 'goal_pose' : 'initialpose'}</code>
            <br />
            {tool === 'goal' ? 'geometry_msgs/PoseStamped' : 'geometry_msgs/PoseWithCovarianceStamped · σxy 0.5 m'} · frame <code>map</code>
          </p>
          <div className="composer-actions">
            <button className="btn btn-ghost" onClick={useCurrent} title="Start from the robot's current pose">
              <Crosshair size={15} /> Current pose
            </button>
            <button className="btn" disabled={!draft} onClick={clear}>
              Clear
            </button>
            <button className="btn btn-primary" disabled={!draft || !id} onClick={send}>
              {tool === 'goal' ? 'Send goal' : 'Set pose'}
            </button>
          </div>
        </section>
      </div>
    </aside>
  );
}
