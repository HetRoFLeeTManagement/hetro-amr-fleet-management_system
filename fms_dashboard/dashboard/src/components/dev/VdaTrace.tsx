import { ArrowLeftRight, Pause, Play, Trash2 } from 'lucide-react';
import { useEffect, useState } from 'react';
import { fetchJson, systemCall, useSystem } from '../../state/systemStore';
import { slot, useVdaTrace, type VdaTraceCell } from '../../state/vdaTraceStore';

/** One row of the fixed table (from GET /api/vda/mapping, built from the bridge's bridge.yaml). */
interface MapRow {
  id: string;
  mqtt: string;
  json: string[];
  ros: string;
  type: string;
  note: string;
}
interface Mapping {
  robots: Record<string, { fleet: string; mqttPrefix: string; in: MapRow[]; out: MapRow[] }>;
}

type Dir = 'out' | 'in';

/**
 * VDA 5050 mode, developer view: the bridge's conversion as a fixed table, topic by topic.
 *   Laptop → AMR: ROS topic on the laptop (left)  |  VDA 5050 JSON topic it becomes (right)
 *   AMR → Laptop: VDA 5050 JSON topic from the AMR (left)  |  ROS topic(s) it becomes on the laptop (right)
 * Rows come from the bridge config (always all of them); each cell shows the latest live message, sampled by the
 * bridge from messages it converts anyway (≈1 per robot and topic per second, every command). Nothing extra is
 * asked of the robots. Sampling runs only while this view is open (server lease, renewed here).
 */
export function VdaTrace() {
  const mode = useSystem(s => s.snap?.mode ?? null);
  const link = useSystem(s => s.link);
  const cells = useVdaTrace(s => s.cells);
  const paused = useVdaTrace(s => s.paused);
  const [map, setMap] = useState<Mapping | null>(null);
  const [err, setErr] = useState<string | null>(null);
  const [dir, setDir] = useState<Dir>('out');
  const [robot, setRobot] = useState<string>('');
  const [, tick] = useState(0);

  useEffect(() => {
    fetchJson<Mapping>('vda/mapping')
      .then(m => {
        setMap(m);
        setRobot(r => r || Object.keys(m.robots)[0] || '');
      })
      .catch(e => setErr((e as Error).message));
  }, []);

  // sampling on + lease renewal every 20 s; off when the view closes
  useEffect(() => {
    if (mode !== 'vda' || link !== 'up') return;
    const on = () => systemCall('vda/trace', { on: true }).catch(e => setErr((e as Error).message));
    on();
    const renew = setInterval(on, 20_000);
    const age = setInterval(() => tick(n => n + 1), 1000);
    return () => {
      clearInterval(renew);
      clearInterval(age);
      systemCall('vda/trace', { on: false }).catch(() => {});
    };
  }, [mode, link]);

  if (mode !== 'vda') return <p className="hint">Only in VDA 5050 mode (top-left switch). In Zenoh mode the robots' ROS topics reach the laptop directly.</p>;

  const r = map?.robots[robot];
  const rows = r ? (dir === 'out' ? r.out : r.in) : [];
  const now = Date.now() / 1000;
  const cellOf = (row: MapRow): VdaTraceCell | undefined =>
    cells[row.id === 'heartbeat' && r ? slot(`fleet:${r.fleet}`, 'out', 'heartbeat') : row.id === 'goal_pose' ? '' : slot(robot, dir, row.id)];

  return (
    <div className="vt2">
      <div className="vt2-bar">
        <div className="seg" role="tablist" aria-label="Direction">
          <button className="seg-btn" role="tab" aria-selected={dir === 'out'} onClick={() => setDir('out')}>
            Laptop → AMR
          </button>
          <button className="seg-btn" role="tab" aria-selected={dir === 'in'} onClick={() => setDir('in')}>
            AMR → Laptop
          </button>
        </div>
        <div className="chips" role="radiogroup" aria-label="Robot">
          {Object.keys(map?.robots ?? {}).map(n => (
            <button key={n} className="chip" role="radio" aria-checked={n === robot} data-active={n === robot || undefined} onClick={() => setRobot(n)}>
              {n}
            </button>
          ))}
        </div>
        <span className="vt2-spacer" />
        <button className="btn btn-sm" title={paused ? 'Resume' : 'Pause (freeze the values)'} onClick={() => useVdaTrace.getState().setPaused(!paused)}>
          {paused ? <Play size={13} /> : <Pause size={13} />}
        </button>
        <button className="btn btn-sm" title="Clear the values" onClick={() => useVdaTrace.getState().clear()}>
          <Trash2 size={13} />
        </button>
      </div>
      {err && (
        <div className="note" data-tone="err">
          {err}
        </div>
      )}
      <div className="vt2-table" role="table" aria-label={dir === 'out' ? 'Laptop to AMR' : 'AMR to laptop'}>
        <div className="vt2-row vt2-head" role="row">
          <div role="columnheader">{dir === 'out' ? 'ROS topic on the laptop (input)' : `VDA 5050 JSON from ${robot} (MQTT)`}</div>
          <div className="vt2-mid" aria-hidden="true">
            <ArrowLeftRight size={14} />
          </div>
          <div role="columnheader">{dir === 'out' ? `VDA 5050 JSON to ${robot} (MQTT)` : 'Converted to ROS on the laptop'}</div>
        </div>
        {rows.map(row => {
          const c = cellOf(row);
          const age = c ? Math.max(0, now - c.rec.t) : null;
          const rosCell = <RosCell row={row} c={c} dir={dir} />;
          const jsonCell = <JsonCell row={row} c={c} />;
          return (
            <div key={row.id} className="vt2-row" role="row" data-stale={age != null && age > 5 ? '' : undefined}>
              <div className="vt2-cell" role="cell">
                {dir === 'out' ? rosCell : jsonCell}
              </div>
              <div className="vt2-mid" aria-hidden="true">
                <span className="vt2-age">{c ? `${c.count}×` : ''}</span>
                <span className="vt2-age">{age == null ? '—' : age < 1 ? 'now' : `${Math.round(age)} s`}</span>
              </div>
              <div className="vt2-cell" role="cell">
                {dir === 'out' ? jsonCell : rosCell}
              </div>
            </div>
          );
        })}
      </div>
      <p className="hint">
        Rows = everything the VDA 5050 bridge converts for {robot || 'this robot'} (from its bridge.yaml). Values = latest sample (≈1/s per topic,
        every command), taken on the laptop from messages it handles anyway — no extra load on the robots or the Wi-Fi.
      </p>
    </div>
  );
}

const pick = (json: unknown, fields: string[]) => {
  if (!json || typeof json !== 'object') return json;
  const o = json as Record<string, unknown>;
  if ('_truncated' in o) return o;
  const sub: Record<string, unknown> = {};
  for (const f of fields) if (f in o) sub[f] = o[f];
  return Object.keys(sub).length ? sub : o;
};

function JsonCell({ row, c }: { row: MapRow; c: VdaTraceCell | undefined }) {
  return (
    <>
      <div className="vt2-topic">{row.mqtt}</div>
      <div className="vt2-type">VDA 5050 JSON · {row.json.join(', ')}</div>
      {c ? <pre className="vt-pre">{JSON.stringify(pick(c.rec.mqtt.json, row.json), null, 2)}</pre> : <div className="vt2-empty">no message yet</div>}
    </>
  );
}

function RosCell({ row, c, dir }: { row: MapRow; c: VdaTraceCell | undefined; dir: Dir }) {
  // out: the ROS input that caused the JSON; in: the ROS message made from the JSON (matched by topic)
  const entry = c
    ? dir === 'out'
      ? c.rec.ros[0]
      : c.rec.ros.find(e => e.topic === row.ros || (row.id === 'tf' && e.topic.endsWith('/tf')) || (row.id === 'battery' && e.topic === row.ros))
    : undefined;
  return (
    <>
      <div className="vt2-topic">{row.ros}</div>
      <div className="vt2-type">{row.type}</div>
      <div className="vt2-note">{row.note}</div>
      {entry ? (
        <pre className="vt-pre">{JSON.stringify(entry.msg, null, 2)}</pre>
      ) : (
        <div className="vt2-empty">
          {row.id === 'goal_pose'
            ? 'sent through /navigate_to_pose → appears in that row'
            : row.id === 'result' || row.id === 'connection'
              ? c
                ? 'used by the talker / listener (not a separate ROS message)'
                : 'no message yet'
              : 'no message yet'}
        </div>
      )}
    </>
  );
}
