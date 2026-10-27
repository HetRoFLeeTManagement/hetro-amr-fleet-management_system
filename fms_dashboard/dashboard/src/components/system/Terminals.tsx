import { Columns2, Download, Eraser, Grid2x2, Loader2, Pause, Play, Save, Search, Square, TerminalSquare, X } from 'lucide-react';
import { useEffect, useMemo, useRef, useState } from 'react';
import { fetchJson, systemCall, useSystem } from '../../state/systemStore';
import { fleetSink } from '../../state/fleetStore';
import { VdaTrace } from '../dev/VdaTrace';

interface Source {
  id: string;
  label: string;
  group: string;
  available: boolean;
}
type StreamState = { state: 'connecting' | 'live' | 'waiting' | 'error' | 'ended'; message: string };

const MAX_LINES = 3000;
/** Not a log file: the live VDA 5050 JSON <-> ROS conversion view (VDA mode only). */
const TRACE_ID = 'vda:trace';
const TRACE_LABEL = 'VDA 5050 conversion (live)';
const LAYOUTS = { 1: Square, 2: Columns2, 4: Grid2x2 } as const;
type Layout = keyof typeof LAYOUTS;

function lineTone(l: string) {
  if (/\b(ERROR|FATAL|CRITICAL|Traceback|FAIL|died|Exception)\b/i.test(l)) return 'err';
  if (/\b(WARN|WARNING)\b/.test(l)) return 'warn';
  if (/RESULT: OK|Managed nodes are active|Registered \d+\/\d+|Started Zenoh router|\bOK\b/.test(l)) return 'ok';
  return undefined;
}

/** One live terminal: an SSE stream of a log source. */
function Terminal({ source, label, onClose, focused, onFocus }: { source: string; label: string; onClose: () => void; focused: boolean; onFocus: () => void }) {
  const [lines, setLines] = useState<string[]>([]);
  const [status, setStatus] = useState<StreamState>({ state: 'connecting', message: '' });
  const [follow, setFollow] = useState(true);
  const [filter, setFilter] = useState('');
  const body = useRef<HTMLPreElement>(null);

  useEffect(() => {
    setLines([]);
    const es = new EventSource(`/api/logs/stream?source=${encodeURIComponent(source)}`);
    es.addEventListener('lines', e => {
      const add = (JSON.parse((e as MessageEvent).data) as { lines: string[] }).lines;
      setLines(prev => {
        const next = prev.concat(add);
        return next.length > MAX_LINES ? next.slice(next.length - MAX_LINES) : next;
      });
    });
    es.addEventListener('status', e => setStatus(JSON.parse((e as MessageEvent).data)));
    es.onerror = () => setStatus(s => (s.state === 'ended' ? s : { state: 'error', message: 'stream interrupted — reconnecting…' }));
    return () => es.close();
  }, [source]);

  const shown = useMemo(() => {
    const q = filter.trim().toLowerCase();
    return q ? lines.filter(l => l.toLowerCase().includes(q)) : lines;
  }, [lines, filter]);

  useEffect(() => {
    if (follow && body.current) body.current.scrollTop = body.current.scrollHeight;
  }, [shown, follow]);

  return (
    <section className={`term${focused ? ' focused' : ''}`} onMouseDown={onFocus}>
      <header className="term-head">
        <span className="term-dot" data-state={status.state} />
        <span className="term-title">{label}</span>
        <span className="term-msg" title={status.message}>
          {status.state === 'live' ? status.message : `${status.state}: ${status.message}`}
        </span>
        <label className="term-filter">
          <Search size={12} />
          <input value={filter} onChange={e => setFilter(e.target.value)} placeholder="filter" />
        </label>
        <button className="icon-btn" title={follow ? 'Pause auto-scroll' : 'Follow live output'} onClick={() => setFollow(!follow)}>
          {follow ? <Pause size={14} /> : <Play size={14} />}
        </button>
        <button className="icon-btn" title="Clear" onClick={() => setLines([])}>
          <Eraser size={14} />
        </button>
        <button className="icon-btn" title="Close terminal" onClick={onClose}>
          <X size={14} />
        </button>
      </header>
      <pre
        ref={body}
        className="term-body"
        onScroll={e => {
          const el = e.currentTarget;
          const atBottom = el.scrollHeight - el.scrollTop - el.clientHeight < 24;
          if (atBottom !== follow) setFollow(atBottom);
        }}
      >
        {shown.map((l, i) => (
          <div key={i} className="term-line" data-tone={lineTone(l)}>
            {l}
          </div>
        ))}
        {!shown.length && <div className="term-empty">{filter ? 'No line matches the filter.' : 'No output yet.'}</div>}
      </pre>
    </section>
  );
}

/** Developer view: every process of the system as a live terminal (laptop processes and robot stacks). */
interface Recording {
  dir: string | null;
  since: number | null;
  totalBytes: number;
  files: { name: string; bytes: number; full: boolean }[];
  robots: Record<string, { state: string; ip?: string }>;
  saved: { name: string; bytes: number; at: number }[];
  savedDir: string;
}
const mb = (b: number) => (b < 1024 * 1024 ? `${Math.max(1, Math.round(b / 1024))} kB` : `${(b / 1024 / 1024).toFixed(1)} MB`);
const hhmm = (t: number) => new Date(t).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });

/** Every terminal is recorded from the moment the control server (dashboard) starts; Save logs packs it into one file. */
function RecordingBar() {
  const [rec, setRec] = useState<Recording | null>(null);
  const [err, setErr] = useState('');
  const [saving, setSaving] = useState(false);
  const [last, setLast] = useState<{ name: string; path: string; bytes: number } | null>(null);
  const load = () =>
    fetchJson<Recording>('logs/recording')
      .then(r => {
        setRec(r);
        setErr('');
      })
      .catch(e => setErr((e as Error).message));
  useEffect(() => {
    load();
    const id = setInterval(load, 5000);
    return () => clearInterval(id);
  }, []);
  const save = async () => {
    setSaving(true);
    try {
      const r = await systemCall<{ name: string; path: string; bytes: number; text: string }>('logs/save', {});
      setLast(r);
      fleetSink.event({ level: 'ok', message: r.text, at: Date.now() });
      load();
    } catch (e) {
      fleetSink.event({ level: 'err', message: `Logs not saved: ${(e as Error).message}`, at: Date.now() });
    } finally {
      setSaving(false);
    }
  };
  if (err) return <div className="rec-bar" data-tone="err">Log recording not available: {err}</div>;
  if (!rec?.since) return <div className="rec-bar">Starting log recording…</div>;
  const robots = Object.entries(rec.robots);
  const live = robots.filter(([, v]) => v.state === 'recording').map(([r]) => r);
  return (
    <div className="rec-bar">
      <span className="rec-dot" aria-hidden />
      <span className="rec-text" title={rec.dir ?? ''}>
        <strong>Recording all terminals</strong> since {hhmm(rec.since)} · {rec.files.length} log{rec.files.length === 1 ? '' : 's'} · {mb(rec.totalBytes)} · robots:{' '}
        {live.length ? live.join(', ') : 'none reachable'}
      </span>
      <span className="rec-robots muted" title={robots.map(([r, v]) => `${r}: ${v.state}`).join('\n')}>
        {robots.length - live.length > 0 && `${robots.length - live.length} robot${robots.length - live.length === 1 ? '' : 's'} waiting (hover)`}
      </span>
      <button className="btn btn-sm btn-primary" onClick={save} disabled={saving} title={`Packs the recording into one .tar.gz in ${rec.savedDir}`}>
        {saving ? <Loader2 size={14} className="spin" /> : <Save size={14} />} Save logs
      </button>
      {(last ?? rec.saved[0]) && (
        <a className="btn btn-sm" href={`/api/logs/download?file=${encodeURIComponent((last ?? rec.saved[0]).name)}`} download title={last?.path ?? `${rec.savedDir}/${rec.saved[0].name}`}>
          <Download size={14} /> {last ? `${last.name} (${mb(last.bytes)})` : 'Last saved'}
        </a>
      )}
    </div>
  );
}

export function Terminals({ onClose }: { onClose: () => void }) {
  const [sources, setSources] = useState<Source[]>([]);
  const [error, setError] = useState('');
  const [open, setOpen] = useState<string[]>([]);
  const [focus, setFocus] = useState(0);
  const [layout, setLayout] = useState<Layout>(2);
  const telemetry = useSystem(s => s.telemetry);
  const mode = useSystem(s => s.snap?.mode ?? null);
  const connect = useSystem(s => s.connect);
  useEffect(() => connect(), [connect]);

  useEffect(() => {
    const load = () =>
      fetchJson<{ sources: Source[] }>('logs/sources')
        .then(d => {
          setSources(d.sources);
          setError('');
        })
        .catch(e => setError((e as Error).message));
    load();
    const id = setInterval(load, 10_000);
    return () => clearInterval(id);
  }, []);

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => e.key === 'Escape' && onClose();
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [onClose]);

  const groups = useMemo(() => {
    const g = new Map<string, Source[]>();
    for (const s of sources) g.set(s.group, [...(g.get(s.group) ?? []), s]);
    return [...g.entries()];
  }, [sources]);
  const label = (id: string) => {
    if (id === TRACE_ID) return TRACE_LABEL;
    const s = sources.find(x => x.id === id);
    return s ? (s.group === 'Laptop' ? s.label : `${s.group} · ${s.label}`) : id;
  };

  /** Clicking a source opens it in the focused pane (or a new pane while there is room). */
  const show = (id: string) => {
    setOpen(prev => {
      if (prev.includes(id)) {
        setFocus(prev.indexOf(id));
        return prev;
      }
      if (prev.length < layout) {
        setFocus(prev.length);
        return [...prev, id];
      }
      const next = [...prev];
      next[Math.min(focus, next.length - 1)] = id;
      return next;
    });
  };
  const close = (i: number) => setOpen(prev => prev.filter((_, k) => k !== i));
  const panes = open.slice(0, layout);

  return (
    <div className="terms-overlay anim-fade" role="dialog" aria-modal="true" aria-label="Developer terminals">
      <div className="terms">
        <header className="terms-head">
          <TerminalSquare size={18} />
          <h2>Developer · live terminals</h2>
          <span className="muted">every process of the fleet, live — like its own terminal</span>
          <div className="terms-layout">
            {(Object.keys(LAYOUTS) as unknown as Layout[]).map(n => {
              const Icon = LAYOUTS[n];
              return (
                <button key={n} className={`icon-btn${Number(layout) === Number(n) ? ' active' : ''}`} title={`${n} terminal${Number(n) === 1 ? '' : 's'}`} onClick={() => setLayout(Number(n) as Layout)}>
                  <Icon size={15} />
                </button>
              );
            })}
          </div>
          <button className="btn btn-sm" onClick={onClose}>
            Close
          </button>
        </header>
        <RecordingBar />
        <div className="terms-main">
          <nav className="terms-nav" aria-label="Log sources">
            {error && <div className="note" data-tone="err">{error}</div>}
            {groups.map(([group, list]) => {
              const online = group !== 'Laptop' ? telemetry?.robots[group]?.online : undefined;
              return (
                <div key={group} className="terms-group">
                  <div className="terms-group-title">
                    {group}
                    {online !== undefined && <span className="pill" data-tone={online ? 'ok' : 'idle'}>{online ? 'online' : 'off'}</span>}
                  </div>
                  {group === 'Laptop' && mode === 'vda' && (
                    <button className={`terms-src vt-src${open.includes(TRACE_ID) ? ' open' : ''}`} onClick={() => show(TRACE_ID)} title="Live samples of what the VDA 5050 bridge converts: robot JSON → ROS and ROS → robot JSON">
                      {TRACE_LABEL}
                    </button>
                  )}
                  {list.map(s => (
                    <button key={s.id} className={`terms-src${open.includes(s.id) ? ' open' : ''}`} disabled={!s.available} onClick={() => show(s.id)} title={s.available ? undefined : 'no log yet'}>
                      {s.label}
                    </button>
                  ))}
                </div>
              );
            })}
          </nav>
          <div className={`terms-grid layout-${layout}`}>
            {panes.map((id, i) =>
              id === TRACE_ID ? (
                <section key={id} className={`term vt-pane${i === focus ? ' focused' : ''}`} onMouseDown={() => setFocus(i)}>
                  <header className="term-head">
                    <span className="term-dot" data-state="live" />
                    <span className="term-title">{TRACE_LABEL}</span>
                    <button className="icon-btn" title="Close" onClick={() => close(i)}>
                      <X size={14} />
                    </button>
                  </header>
                  <div className="vt-pane-body">
                    <VdaTrace />
                  </div>
                </section>
              ) : (
                <Terminal key={id} source={id} label={label(id)} focused={i === focus} onFocus={() => setFocus(i)} onClose={() => close(i)} />
              ),
            )}
            {!panes.length && (
              <div className="empty">
                <strong>Pick a process on the left</strong>
                <span>Bringup, Nav2, the robot routers, RMF, the launcher… each opens as a live terminal. Up to {layout} side by side.</span>
              </div>
            )}
          </div>
        </div>
      </div>
    </div>
  );
}
