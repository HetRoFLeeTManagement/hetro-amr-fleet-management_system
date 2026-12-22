#!/usr/bin/env node
// Control server: lets the dashboard start/stop the robot stacks (Fleet_Zenoh.sh) and the Open-RMF
// processes on the hub laptop. A browser cannot run shell commands, so this small HTTP server does it
// and streams progress back over Server-Sent Events. No npm dependencies.
//
//   node server/control-server.mjs            (or: npm run control)
//
// Listens on 127.0.0.1:8787. The Vite dev server proxies /api here (vite.config.ts). Requests that come
// through the proxy from another machine are refused unless CONTROL_ALLOW_LAN=1, because these endpoints
// drive real robots.

import { spawn } from 'node:child_process';
import fs from 'node:fs';
import http from 'node:http';
import net from 'node:net';
import os from 'node:os';
import path from 'node:path';
import * as YAML from 'js-yaml';

const HOME = os.homedir();
const PORT = Number(process.env.CONTROL_PORT ?? 8787);
const HOST = process.env.CONTROL_HOST ?? '127.0.0.1';
const ALLOW_LAN = process.env.CONTROL_ALLOW_LAN === '1';
// The workspace this dashboard sits in (<ws>/fms_dashboard/dashboard/server/ -> <ws>), so a clone works in any folder.
const ROS2_FLEET = process.env.ROS2_FLEET ?? path.resolve(path.dirname(new URL(import.meta.url).pathname), '../../..');
// Every fleet script lives in ~/ros2_fleet/scripts since 2026-10-27 (was ~/Desktop and src/vda5050_connector/launcher):
//   scripts/fleet_common.sh (robots, IPs, SSH users, containers), scripts/zenoh/, scripts/vda5050/, scripts/tasks/
const SCRIPTS = process.env.FLEET_SCRIPTS ?? path.join(ROS2_FLEET, 'scripts');
const FLEET_SCRIPT = process.env.FLEET_SCRIPT ?? path.join(SCRIPTS, 'zenoh/Fleet_Zenoh.sh');
const FLEET_COMMON = process.env.FLEET_COMMON ?? path.join(SCRIPTS, 'fleet_common.sh');
// The fleet computer's address comes from fleet_network.conf at the top of the workspace (one place for the whole fleet).
const fleetNetwork = (() => {
  try {
    return Object.fromEntries(fs.readFileSync(path.join(ROS2_FLEET, 'fleet_network.conf'), 'utf8').split('\n')
      .map(l => l.replace(/#.*/, '').trim().match(/^(\w+)=(\S+)$/)).filter(Boolean).map(m => [m[1], m[2]]));
  } catch { return {}; }
})();
const LAPTOP_ROUTER = { host: process.env.LAPTOP_ROUTER_IP ?? fleetNetwork.FLEET_LAPTOP_IP ?? '192.168.0.140', port: 7447 };
const LOG_DIR = path.join(ROS2_FLEET, 'log/dashboard_control');
fs.mkdirSync(LOG_DIR, { recursive: true });

// Same environment as the `zenoh0` alias: a client of the laptop router, domain 0.
const ZENOH_ENV =
  `source /opt/ros/humble/setup.bash && source ${ROS2_FLEET}/install/setup.bash && ` +
  `export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0 PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0 && ` +
  `export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/${LAPTOP_ROUTER.host}:${LAPTOP_ROUTER.port}"]'`;

// ---------------------------------------------------------------- communication mode (2026-10-14)
// 'zenoh': Fleet_Zenoh.sh, rmw_zenoh, every robot's router linked to the laptop router (:7447).
// 'vda':   Fleet_VDA.sh, VDA 5050 JSON over MQTT (Mosquitto :1883); ROS never leaves a machine (CycloneDDS on
//          127.0.0.1). The laptop's fleet_vda5050_bridge (talker + listener) re-creates every robot's topics,
//          actions and services on the laptop graph, so RMF and fleet_bridge.py run unchanged - only their
//          environment differs (~/ros2_fleet/src/vda5050_connector/VDA5050_FLEET_COMPLETE_GUIDE.md §8, §11).
//          Robot-internal topics (scan, costmaps, plans) do not reach the laptop in this mode.
// The choice is kept in dashboard_data/comm_mode.json; switching needs every robot back on its dock (see /api/mode).
const VDA_ROOT = process.env.VDA_ROOT ?? path.join(ROS2_FLEET, 'src/vda5050_connector');
const VDA_SCRIPT = path.join(SCRIPTS, 'vda5050/Fleet_VDA.sh'); // code + dds/ stay in VDA_ROOT
const BROKER = { host: '127.0.0.1', port: 1883 };
const VDA_ENV = `source ${VDA_ROOT}/dds/env_localhost.sh >/dev/null && export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0`;
// 'zenoh-select' (2026-11-29): Zenoh mode where each robot router only lets what Open-RMF needs over Wi-Fi (Fleet_Zenoh.sh
// ZSELKEYS -> robot_zenoh.sh access-control allow-list); scan, costmaps, Nav2 internals, other robots' TF stay on the robot.
// Everywhere else it behaves exactly like 'zenoh' (same launcher, ROS environment and laptop router).
const MODES = ['zenoh', 'zenoh-select', 'vda'];
const MODE_FILE = path.join(ROS2_FLEET, 'dashboard_data/comm_mode.json');
function readMode() {
  try {
    const m = JSON.parse(fs.readFileSync(MODE_FILE, 'utf8')).mode;
    return MODES.includes(m) ? m : null;
  } catch {
    return null;
  }
}
function writeMode(m) {
  fs.mkdirSync(path.dirname(MODE_FILE), { recursive: true });
  fs.writeFileSync(`${MODE_FILE}.tmp`, JSON.stringify({ mode: m, at: new Date().toISOString() }, null, 2));
  fs.renameSync(`${MODE_FILE}.tmp`, MODE_FILE);
}
let mode = readMode(); // null until the operator chose one in the dashboard
const rosEnv = () => (mode === 'vda' ? VDA_ENV : ZENOH_ENV);
// 2026-12-13 TEMPORARY "Map 2" (momap hall): site choice kept in dashboard_data/site.json. Map 2 = ~/ros2_fleet/map2_tmp
// (RMF nav graph + limo1 config with charger_5) and Fleet_Zenoh_map2.sh (limo1 Nav2 on /workspace/map2_tmp). Only the
// robots/adapters listed in SITE2_ROBOTS / SITE2_ADAPTERS are set up for Map 2; the rest are refused while it is selected.
const SITES = ['map1', 'map2'];
const SITE_FILE = path.join(ROS2_FLEET, 'dashboard_data/site.json');
const MAP2_DIR = path.join(ROS2_FLEET, 'map2_tmp');
const MAP2_SCRIPT = path.join(SCRIPTS, 'zenoh/Fleet_Zenoh_map2.sh');
const MAP2_VDA_SCRIPT = path.join(SCRIPTS, 'vda5050/Fleet_VDA_map2.sh'); // VDA 5050 is map-agnostic (map coordinates, mapId L1)
const SITE2_ROBOTS = ['limo1', 'limo2', 'hiwonder1', 'hiwonder2', 'turtlebot1']; 
const SITE2_ADAPTERS = ['limo1', 'limo2', 'hiwonder1', 'hiwonder2', 'turtlebot1'];   // one RMF fleet per robot
function readSite() {
  try {
    const v = JSON.parse(fs.readFileSync(SITE_FILE, 'utf8')).site;
    return SITES.includes(v) ? v : 'map1';
  } catch {
    return 'map1';
  }
}
function writeSite(v) {
  fs.mkdirSync(path.dirname(SITE_FILE), { recursive: true });
  fs.writeFileSync(`${SITE_FILE}.tmp`, JSON.stringify({ site: v, at: new Date().toISOString() }, null, 2));
  fs.renameSync(`${SITE_FILE}.tmp`, SITE_FILE);
}
let site = readSite();
const fleetScript = () => (mode === 'vda' ? (site === 'map2' ? MAP2_VDA_SCRIPT : VDA_SCRIPT) : site === 'map2' ? MAP2_SCRIPT : FLEET_SCRIPT);
// VDA mode, shared robots (limo2: other people's jack / AprilTag work on it): `Fleet_VDA.sh start|stop` would kill every
// ROS / jack process on the robot, so these start step by step (bringup → nav → watchdog → payload → vda) and stop
// with `stop-own` = only the process groups those steps started (VDA5050_FLEET_COMPLETE_GUIDE.md §10, §18.1).
const VDA_STEP_ROBOTS = (process.env.VDA_STEP_ROBOTS ?? 'limo2').split(',').filter(Boolean);
// 2026-12-14: + shelf (limo2 shelf_ops: /limo2/shelf_pick|shelf_drop; robots without SHELF_OPS=1 just print OK)
const VDA_STEPS = ['bringup', 'nav', 'watchdog', 'payload', 'shelf', 'vda'];
const stepRobot = r => mode === 'vda' && VDA_STEP_ROBOTS.includes(r);
// bash -c STEP_RUNNER <launcher> start|stop <whole robots a,b> <step robots c,d>. Whole robots go through the normal
// `start|stop`, step robots one step after the other (a step only counts when it printed "RESULT: OK (<step>)"),
// all robots in parallel. Output keeps the launcher's own "[robot] …" lines, so parseFleetLine reads it unchanged.
const STEP_RUNNER = `
S=$0; ACTION=$1; WHOLE=$2; STEPPED=$3; pids=(); rc=0
own() {
  local r=$1 st t
  "$S" stop-own --robots "$r"
  [ "$ACTION" = stop ] && return 0
  "$S" clock --robots "$r"            # same NTP offset check as a whole-robot start (prints "clock offset ...")
  t=$(mktemp)
  for st in ${VDA_STEPS.join(' ')}; do
    "$S" "$st" --robots "$r" 2>&1 | tee "$t"
    grep -q "RESULT: OK ($st)" "$t" || { rm -f "$t"; "$S" status --robots "$r"; return 1; }
  done
  rm -f "$t"; "$S" status --robots "$r"
}
[ -n "$WHOLE" ] && { "$S" "$ACTION" --robots "$WHOLE" & pids+=($!); }
for r in \${STEPPED//,/ }; do own "$r" & pids+=($!); done
for p in "\${pids[@]}"; do wait "$p" || rc=1; done
exit $rc
`;

// ---------------------------------------------------------------- robots (Fleet_Zenoh.sh / Fleet_VDA.sh)

/** Robot list = ZROBOTS in Fleet_Zenoh.sh, so the launcher stays the single source of truth. */
function readRobots() {
  try {
    const m = fs.readFileSync(FLEET_SCRIPT, 'utf8').match(/^ZROBOTS=\(([^)]*)\)/m);
    const names = m?.[1].trim().split(/\s+/).filter(n => /^[a-z0-9_]+$/i.test(n));
    if (names?.length) return names;
  } catch {}
  return ['limo1', 'limo2', 'hiwonder1', 'hiwonder2', 'turtlebot1'];
}
const ROBOTS = readRobots();
// Start-up stages as each launcher reports them (robot_zenoh.sh: router first; robot_vda.sh: VDA 5050 node last).
const STAGES_OF = { zenoh: ['clock', 'router', 'bringup', 'nav', 'watchdog'], 'zenoh-select': ['clock', 'router', 'bringup', 'nav', 'watchdog'], vda: ['clock', 'bringup', 'nav', 'watchdog', 'vda'] };
const stagesNow = () => STAGES_OF[mode ?? 'zenoh'];

const blankRobot = () => ({
  stages: Object.fromEntries(stagesNow().map(s => [s, 'idle'])), // idle | pending | running | ok | fail | skipped
  result: null, // null | 'ok' | 'fail'
  detail: '',
  status: null, // last `Fleet_Zenoh.sh status`: { processes, nav, watchdog, routerCloses, reachable, at }
});

const state = {
  robots: Object.fromEntries(ROBOTS.map(r => [r, blankRobot()])),
  job: null, // { id, action, robots, startedAt, endedAt, exitCode, log: string[] }
  laptopRouter: false,
  fms: {},
};

let jobSeq = 0;
const LOG_KEEP = 400;

function pushLog(line) {
  const job = state.job;
  if (!job) return;
  job.log.push(line);
  if (job.log.length > LOG_KEEP) job.log.splice(0, job.log.length - LOG_KEEP);
}

function setStage(r, stage, value) {
  const rs = state.robots[r];
  if (rs) rs.stages[stage] = value;
}

/** Marks the robot's running stage as failed (or the first not-yet-done one). */
function failCurrent(r, reason) {
  const rs = state.robots[r];
  if (!rs) return;
  const S = stagesNow();
  const cur = S.find(s => rs.stages[s] === 'running') ?? S.find(s => rs.stages[s] === 'pending');
  if (cur) rs.stages[cur] = 'fail';
  for (const s of S) if (rs.stages[s] === 'pending') rs.stages[s] = 'idle';
  rs.result = 'fail';
  rs.detail = reason;
}

/** Turns one line of Fleet_Zenoh.sh output into stage updates. Format: see Fleet_Zenoh.sh / robot_zenoh.sh. */
function parseFleetLine(raw) {
  const line = raw.replace(/\x1b\[[0-9;]*m/g, '').trimEnd();
  if (!line.trim()) return;
  pushLog(line);
  const m = line.match(/^\s*(OK|FAIL|WARN)?\s*\[([A-Za-z0-9_]+)\]\s*(.*)$/);
  if (!m) return;
  const [, mark, r, msg] = m;
  const rs = state.robots[r];
  if (!rs) return;
  const job = state.job;
  const inStart = job?.action === 'start' && !job.endedAt && job.robots.includes(r);
  const starting = inStart && !rs.result;
  // robot_zenoh.sh / robot_vda.sh print the first error lines right after "RESULT: FAIL" - keep them with the robot.
  if (inStart && rs.result === 'fail' && !/^(processes|nav|router transport|watchdog|vda5050 node):|^not reachable/.test(msg)) {
    if (rs.detail.length < 300) rs.detail += ` · ${msg.trim()}`;
    return;
  }

  // `status` lines (also printed in the summary after `start`)
  let s;
  if ((s = msg.match(/^processes: (\d+)/))) return void (rs.status = { ...(rs.status ?? {}), processes: Number(s[1]), reachable: true, at: Date.now() });
  // robot_zenoh.sh counts "Managed nodes are active" in the LAST nav.log, so it still says ACTIVE after a stop.
  if ((s = msg.match(/^nav: (ACTIVE|not active)/)))
    return void (rs.status = { ...(rs.status ?? {}), nav: s[1] === 'ACTIVE' && (rs.status?.processes ?? 1) > 0, at: Date.now() });
  if ((s = msg.match(/^router transport closes: (\d+)/))) return void (rs.status = { ...(rs.status ?? {}), routerCloses: Number(s[1]), at: Date.now() });
  if ((s = msg.match(/^watchdog: (running|not running)/))) return void (rs.status = { ...(rs.status ?? {}), watchdog: s[1] === 'running', at: Date.now() });
  if ((s = msg.match(/^vda5050 node: (running|NOT running)/))) return void (rs.status = { ...(rs.status ?? {}), vda: s[1] === 'running', at: Date.now() });
  if (/^not reachable/.test(msg)) {
    rs.status = { processes: 0, nav: false, watchdog: false, reachable: false, at: Date.now() };
    if (starting) failCurrent(r, 'not reachable (robot off or not on the Fleet Wi-Fi)');
    return;
  }
  if (/^stop: (nothing running|all stopped)/.test(msg) && job?.action === 'stop') {
    rs.status = { processes: 0, nav: false, watchdog: false, reachable: true, at: Date.now() };
    rs.detail = msg.replace(/^stop: /, '');
    return;
  }
  // shared robot (VDA mode, step mode): "stop-own: <step> stopped" / "stop-own: nothing of ours running".
  // Other people's processes may still run on it, but nothing of the fleet stack the dashboard started.
  if (/^stop-own: /.test(msg) && job?.action === 'stop') {
    rs.status = { processes: 0, nav: false, watchdog: false, reachable: true, at: Date.now() };
    rs.detail = /nothing of ours/.test(msg) ? 'nothing of the dashboard\'s running (shared robot)' : 'stopped (only what the dashboard started; shared robot)';
    return;
  }
  if (!starting) return;

  // Step lines: robot_zenoh.sh "1/4 router, 2/4 bringup, 3/4 navigation, 4/4 RMF watchdog";
  // robot_vda.sh "1/4 bringup, 2/4 navigation, 3/4 RMF watchdog, 4/4 VDA 5050 robot node".
  const S = stagesNow();
  const advance = (stage, detail) => {
    if (!S.includes(stage)) return;
    for (const st of S.slice(0, S.indexOf(stage))) if (rs.stages[st] !== 'skipped' && rs.stages[st] !== 'fail') rs.stages[st] = 'ok';
    rs.stages[stage] = 'running';
    if (detail !== undefined) rs.detail = detail;
  };
  if (/clock offset/.test(msg)) {
    if (mark === 'FAIL') return failCurrent(r, msg);
    setStage(r, 'clock', 'ok');
    rs.detail = msg;
  } else if (/no NTP offset/.test(msg)) {
    setStage(r, 'clock', 'ok');
    rs.detail = 'clock not checked (no NTP offset)';
  } else if (/^1\/4 router/.test(msg)) {
    advance('router', 'starting Zenoh router');
  } else if (/^\d\/4 bringup/.test(msg)) {
    advance('bringup', msg.replace(/^\d\/4 /, ''));
  } else if (/^\d\/4 navigation/.test(msg)) {
    advance('nav', 'waiting for Nav2 "Managed nodes are active"');
  } else if (/^\d\/4 RMF watchdog/.test(msg)) {
    advance('watchdog', 'starting RMF watchdog');
  } else if (/^\d\/4 watchdog skipped/.test(msg)) {
    advance('watchdog');
    setStage(r, 'watchdog', 'skipped');
  } else if (/^\+\s+payload server/.test(msg)) {
    rs.detail = 'starting the jack server (payload)';
  } else if (/WARNING: payload server not up/.test(msg)) {
    rs.detail = 'jack server not up (deliveries need it) - see payload log';
  } else if (/^\+\s+shelf_ops/.test(msg)) {
    rs.detail = 'starting shelf_ops (shelf pick / drop)';
  } else if (/WARNING: shelf_ops not up/.test(msg)) {
    rs.detail = 'shelf_ops not up (deliveries will be held) - see shelf_ops log';
  } else if (/WARNING: AprilTag node not loaded/.test(msg)) {
    rs.detail = 'AprilTag pipeline not loaded yet (shelf pick needs it) - see bringup log';
  } else if (/^4\/4 VDA 5050/.test(msg)) {
    advance('vda', 'starting the VDA 5050 node (MQTT to the laptop broker)');
  } else if ((s = msg.match(/^RESULT: OK \((bringup|nav|watchdog|payload|shelf)\)/))) {
    // one step of a shared robot's step-by-step start (the last one, "vda", is the whole stack)
    const st = s[1] === 'payload' || s[1] === 'shelf' ? 'watchdog' : s[1];
    if (S.includes(st)) rs.stages[st] = 'ok';
    if (s[1] !== 'payload' && s[1] !== 'shelf') rs.detail = `${s[1] === 'nav' ? 'Nav2' : s[1]} up`;
  } else if (/^RESULT: OK/.test(msg)) {
    for (const st of S) if (rs.stages[st] === 'running' || rs.stages[st] === 'pending') rs.stages[st] = 'ok';
    rs.result = 'ok';
    rs.detail = 'stack up';
  } else if ((s = msg.match(/^RESULT: FAIL\s*(.*)/))) {
    // The reason names the stage ("router did not start", "bringup", "navigation", "watchdog died", "VDA 5050 node not connected").
    const reason = s[1] || 'failed';
    const named = /^router/.test(reason) ? 'router' : /^bringup/.test(reason) ? 'bringup' : /^navigation/.test(reason) ? 'nav' : /^watchdog/.test(reason) ? 'watchdog' : /^VDA 5050/.test(reason) ? 'vda' : null;
    const stage = named && S.includes(named) ? named : null;
    if (stage) {
      for (const st of S.slice(0, S.indexOf(stage))) if (rs.stages[st] !== 'skipped') rs.stages[st] = 'ok';
      rs.stages[stage] = 'running';
    }
    failCurrent(r, `${stage === 'vda' ? 'VDA 5050 node' : stage ?? 'start'} failed${s[1] && !stage ? `: ${reason}` : ''}`);
  } else if (/^stop(-own)?:/.test(msg)) {
    rs.detail = `old stack: ${msg.replace(/^stop(-own)?: /, '')}`;
  }
}

function runFleet(action, robots) {
  if (state.job && !state.job.endedAt) throw httpError(409, `"${state.job.action}" is still running`);
  const id = ++jobSeq;
  state.job = { id, action, robots, startedAt: Date.now(), endedAt: null, exitCode: null, log: [] };
  if (action === 'start')
    for (const r of robots) {
      state.robots[r] = { ...blankRobot(), status: state.robots[r].status };
      for (const s of stagesNow()) state.robots[r].stages[s] = 'pending';
      state.robots[r].detail = 'queued';
    }

  // Output goes to a file (not a pipe) so a restart of this server can't SIGPIPE a half-started robot.
  const logFile = path.join(LOG_DIR, `fleet_${action}_${new Date().toISOString().replace(/[:.]/g, '-')}.log`);
  const fd = fs.openSync(logFile, 'w');
  const script = fleetScript();
  const stepped = ['start', 'stop'].includes(action) ? robots.filter(stepRobot) : [];
  const whole = robots.filter(r => !stepped.includes(r));
  const [cmd, args] = stepped.length
    ? ['bash', ['-c', STEP_RUNNER, script, action, whole.join(','), stepped.join(',')]]
    : [script, [action, '--robots', robots.join(',')]];
  const child = spawn(cmd, args, {
    cwd: path.dirname(script),
    stdio: ['ignore', fd, fd],
    detached: true,
    env: mode === 'zenoh-select' ? { ...process.env, ZENOH_SELECT: '1' } : process.env,
  });
  fs.closeSync(fd);
  if (whole.length) pushLog(`$ ${path.basename(script)} ${action} --robots ${whole.join(',')}   (log: ${logFile})`);
  for (const r of stepped)
    pushLog(`$ ${path.basename(script)} ${action === 'start' ? `stop-own, then ${VDA_STEPS.join(' → ')}` : 'stop-own'} --robots ${r}   (shared robot: only its own processes${whole.length ? '' : `; log: ${logFile}`})`);

  let pos = 0;
  let partial = '';
  const pump = () => {
    let buf;
    try {
      buf = fs.readFileSync(logFile);
    } catch {
      return;
    }
    if (buf.length <= pos) return;
    const text = partial + buf.subarray(pos).toString('utf8');
    pos = buf.length;
    const lines = text.split('\n');
    partial = lines.pop() ?? '';
    lines.forEach(parseFleetLine);
    broadcast();
  };
  const timer = setInterval(pump, 300);
  child.on('error', err => pushLog(`error: ${err.message}`));
  child.on('exit', code => {
    clearInterval(timer);
    pump();
    if (partial) parseFleetLine(partial);
    const job = state.job;
    if (job?.id === id) {
      job.endedAt = Date.now();
      job.exitCode = code;
      if (action === 'start') {
        for (const r of robots) if (!state.robots[r].result) failCurrent(r, 'launcher ended without a result for this robot');
        ensureAdapters(robots.filter(r => state.robots[r].result === 'ok'));
      }
    }
    checkLaptopRouter().then(broadcast);
  });
  broadcast();
  return state.job;
}

/** The laptop end of the robot links: Zenoh router :7447 (zenoh mode) or the MQTT broker :1883 (VDA mode). */
function checkLaptopRouter() {
  return new Promise(resolve => {
    const sock = net.connect({ ...(mode === 'vda' ? BROKER : LAPTOP_ROUTER), timeout: 1500 });
    const done = ok => {
      sock.destroy();
      state.laptopRouter = ok;
      resolve(ok);
    };
    sock.once('connect', () => done(true));
    sock.once('timeout', () => done(false));
    sock.once('error', () => done(false));
  });
}

// ---------------------------------------------------------------- reachability (before starting)

/** `[robot]="value"` entries of one `declare -A NAME=( … )` block in fleet_common.sh. */
function readAssoc(name) {
  try {
    const text = fs.readFileSync(FLEET_COMMON, 'utf8');
    const block = text.match(new RegExp(`declare -A ${name}=\\(([\\s\\S]*?)\\)\\s*$`, 'm'))?.[1] ?? '';
    return Object.fromEntries([...block.matchAll(/\[([A-Za-z0-9_]+)\]=(?:"([^"]*)"|([^\s")]+))/g)].map(m => [m[1], m[2] ?? m[3]]));
  } catch {
    return {};
  }
}
const MACS = readAssoc('MAC');
// fleet_common.sh still groups both Limos as "limo"; since 2026-10-07 each Limo has its own RMF fleet
// (~/ros2_fleet/src/limo1_fleet, limo2_fleet: limo2 has the screw jack for deliveries).
const FLEET_OF = readAssoc('FLEETOF');   // robot -> its own fleet (scripts/fleet_common.sh)
const SUBNET = LAPTOP_ROUTER.host.split('.').slice(0, 3).join('.');

function cachedIps() {
  try {
    const text = fs.readFileSync(path.join(HOME, '.limo_ips'), 'utf8');
    return Object.fromEntries([...text.matchAll(/^IP_([A-Za-z0-9_]+)=([0-9.]+)/gm)].map(m => [m[1], m[2]]));
  } catch {
    return {};
  }
}

const tcpOpen = (host, port, ms = 1000) =>
  new Promise(resolve => {
    const s = net.connect({ host, port, timeout: ms });
    const done = ok => {
      s.destroy();
      resolve(ok);
    };
    s.once('connect', () => done(true));
    s.once('timeout', () => done(false));
    s.once('error', () => done(false));
  });

const run = (cmd, args) =>
  new Promise(resolve => {
    let out = '';
    const p = spawn(cmd, args, { stdio: ['ignore', 'pipe', 'ignore'] });
    p.stdout.on('data', d => (out += d));
    p.on('close', () => resolve(out));
    p.on('error', () => resolve(''));
  });

/** ip → MAC from the kernel neighbour table. */
async function neighbours() {
  const map = {};
  for (const line of (await run('ip', ['neigh', 'show'])).split('\n')) {
    const m = line.match(/^([0-9.]+) .* lladdr ([0-9a-f:]{17})/i);
    if (m) map[m[1]] = m[2].toLowerCase();
  }
  return map;
}

/** Peer IPs with an established TCP link to the laptop Zenoh router (= robot routers that are linked), or in
 *  VDA mode to the MQTT broker (= the robot's VDA 5050 node is connected). */
async function zenohPeers() {
  const out = await run('ss', ['-Htn', 'state', 'established', `( sport = :${mode === 'vda' ? BROKER.port : LAPTOP_ROUTER.port} )`]);
  return new Set([...out.matchAll(/\s(?:\[::ffff:)?([0-9.]+)\]?:\d+\s*$/gm)].map(m => m[1]));
}

let reachCache = null;
async function reach() {
  if (reachCache && Date.now() - reachCache.at < 3000) return reachCache;
  const cache = cachedIps();
  const result = {};
  let neigh = await neighbours();
  // Robots drop ICMP, so "on the Wi-Fi" = SSH port open at the IP whose MAC is the robot's (DHCP moves IPs).
  const tryCached = async r => {
    const ip = cache[r];
    if (ip && (await tcpOpen(ip, 22)) && (neigh = await neighbours())[ip] === MACS[r]?.toLowerCase()) return ip;
    return null;
  };
  const ips = Object.fromEntries(await Promise.all(ROBOTS.map(async r => [r, await tryCached(r)])));
  if (ROBOTS.some(r => !ips[r] && MACS[r])) {
    // One sweep of the subnet fills the neighbour table for every robot (same as fleet_common.sh sweep_once).
    await Promise.all(Array.from({ length: 254 }, (_, i) => tcpOpen(`${SUBNET}.${i + 1}`, 22, 800)));
    neigh = await neighbours();
    for (const r of ROBOTS) {
      if (ips[r] || !MACS[r]) continue;
      const ip = Object.keys(neigh).find(k => neigh[k] === MACS[r].toLowerCase());
      if (ip && (await tcpOpen(ip, 22))) ips[r] = ip;
    }
  }
  const peers = await zenohPeers();
  for (const r of ROBOTS)
    result[r] = { fleet: FLEET_OF[r] ? `${FLEET_OF[r]}_fleet` : null, ip: ips[r], wifi: !!ips[r], zenohLinked: !!ips[r] && peers.has(ips[r]) };
  reachCache = { at: Date.now(), laptopRouter: await checkLaptopRouter(), robots: result };
  return reachCache;
}

// ---------------------------------------------------------------- FMS (Open-RMF on the laptop)

// srcDir: package folder under ~/ros2_fleet/src; its nav_graph/0.yaml is the graph (each fleet keeps its own copy).
const adapter = (fleet, pkg, srcDir = `${fleet}_fleet`, graphDir = srcDir) => ({
  label: `${fleet} adapter`,
  kind: 'adapter',
  // a getter: the config + graph follow the site chosen in the dashboard (Map 2 = ~/ros2_fleet/map2_tmp, temporary)
  get cmd() {
    const map2 = site === 'map2';
    return (
      `cd ${ROS2_FLEET} && exec ros2 run ${pkg} fleet_adapter ` +
      `-c ${map2 ? `${MAP2_DIR}/config` : `${ROS2_FLEET}/src/${srcDir}/config`}/${fleet}_fleet_config.yaml ` +
      `-n ${map2 ? MAP2_DIR : `${ROS2_FLEET}/src/${graphDir}`}/nav_graph/0.yaml`
    );
  },
  match: new RegExp(`/${fleet}_fleet_config\\.yaml`),
});

// Start order matters: schedule → dispatcher → adapters (FMS_STARTUP_FOR_DASHBOARD.md §4).
const FMS = {
  schedule: { label: 'Traffic schedule', kind: 'core', cmd: 'exec ros2 run rmf_traffic_ros2 rmf_traffic_schedule', match: /rmf_traffic_schedule/ },
  dispatcher: { label: 'Task dispatcher', kind: 'core', cmd: 'exec ros2 run rmf_task_ros2 rmf_task_dispatcher', match: /rmf_task_dispatcher/ },
  // The old combined limo_fleet_adapter must NOT run next to these two (it would register both Limos again).
  limo1: adapter('limo1', 'limo1_fleet_adapter', 'limo1_fleet'),
  limo2: adapter('limo2', 'limo2_fleet_adapter', 'limo2_fleet'),
  hiwonder1: adapter('hiwonder1', 'hiwonder1_fleet_adapter'),
  hiwonder2: adapter('hiwonder2', 'hiwonder2_fleet_adapter'),
  turtlebot1: adapter('turtlebot1', 'turtlebot1_fleet_adapter'),
};
const fmsLog = name => path.join(LOG_DIR, `fms_${name}.log`);

/** PIDs whose command line matches (read from /proc, so processes started from a terminal count too). */
function findPids(re) {
  const pids = [];
  for (const d of fs.readdirSync('/proc')) {
    if (!/^\d+$/.test(d) || Number(d) === process.pid) continue;
    let cmd;
    try {
      cmd = fs.readFileSync(`/proc/${d}/cmdline`, 'utf8').replace(/\0/g, ' ').trim();
    } catch {
      continue;
    }
    if (cmd && re.test(cmd) && !/^(grep|pgrep|bash -c .*grep)/.test(cmd)) pids.push(Number(d));
  }
  return pids;
}

function fdTarget(pid, fd) {
  try {
    return fs.readlinkSync(`/proc/${pid}/fd/${fd}`);
  } catch {
    return null;
  }
}

function tail(file, n = 60) {
  try {
    const st = fs.statSync(file);
    const fd = fs.openSync(file, 'r');
    const len = Math.min(st.size, 64 * 1024);
    const buf = Buffer.alloc(len);
    fs.readSync(fd, buf, 0, len, st.size - len);
    fs.closeSync(fd);
    return { lines: buf.toString('utf8').split('\n').filter(Boolean).slice(-n), mtime: st.mtimeMs };
  } catch {
    return { lines: [], mtime: 0 };
  }
}

const launched = {}; // name → launch time (only for processes this server started)
const stoppedByUs = new Set(); // components stopped through the dashboard (a clean stop, not a crash)
const registered = {}; // adapter → its "Registered N/M robots: […]" line for the current launch

function fmsStatus() {
  const out = {};
  for (const [name, c] of Object.entries(FMS)) {
    const pids = findPids(c.match);
    const running = pids.length > 0;
    // After a restart of this server: a process whose stdout is our log file was started by the dashboard.
    if (running && !launched[name] && pids.some(pid => fdTarget(pid, 1) === fmsLog(name))) launched[name] = fs.statSync(fmsLog(name)).mtimeMs;
    const own = launched[name] && running;
    const { lines } = own ? tail(fmsLog(name), 200) : { lines: [] };
    let detail = running ? (own ? 'running' : 'running (started outside the dashboard)') : 'stopped';
    let ready = running && c.kind === 'core';
    if (c.kind === 'adapter' && own) {
      // The adapter logs every leg, so its one "Registered N/M robots" line scrolls out of the tail: remember it.
      if (!registered[name]) {
        const m = (() => { try { return fs.readFileSync(fmsLog(name), 'utf8').match(/Registered \d+\/\d+ robots: .*$/m); } catch { return null; } })();
        if (m) registered[name] = m[0];
      }
      const reg = registered[name] ?? [...lines].reverse().find(l => /No robots registered|Waiting for initial pose|SKIPPING/.test(l));
      if (reg) {
        const m = reg.match(/Registered (\d+)\/(\d+) robots: (.*)$/);
        if (m) {
          detail = `registered ${m[1]}/${m[2]} robots ${m[3]}`;
          ready = true;
        } else if (/No robots registered/.test(reg)) detail = 'no robots registered — exiting';
        else if (/SKIPPING/.test(reg)) detail = reg.replace(/^.*\] /, '').slice(0, 120);
        else detail = (reg.match(/Waiting for initial pose AND BMS of \S+/)?.[0] ?? 'waiting for robots') + '…';
      } else detail = 'starting…';
    } else if (c.kind === 'adapter' && running) ready = true;
    if (!running && launched[name]) {
      const lines = tail(fmsLog(name), 30).lines;
      const interrupted = lines.some(l => /KeyboardInterrupt|\[ros2run\]: Interrupt|signal_handler\(signum=2\)/.test(l));
      const last = [...lines].reverse().find(l => /error|ERROR|exception/.test(l) && !/KeyboardInterrupt/.test(l));
      detail = interrupted || stoppedByUs.has(name) ? 'stopped' : last ? `exited: ${last.replace(/^.*\] /, '').slice(0, 120)}` : 'exited';
    }
    out[name] = { label: c.label, kind: c.kind, running, ready, pids, detail, since: own ? launched[name] : null };
  }
  return out;
}

function startFms(name) {
  const c = FMS[name];
  if (findPids(c.match).length) return false; // never start a second schedule/dispatcher/adapter
  const fd = fs.openSync(fmsLog(name), 'w');
  const child = spawn('bash', ['-c', `${rosEnv()} && ${c.cmd}`], { stdio: ['ignore', fd, fd], detached: true, cwd: HOME });
  fs.closeSync(fd);
  child.unref();
  launched[name] = Date.now();
  stoppedByUs.delete(name);
  delete registered[name];
  return true;
}

function stopPids(pids, graceMs = 8000) {
  for (const p of pids) try { process.kill(p, 'SIGINT'); } catch {}
  return new Promise(resolve => {
    const t0 = Date.now();
    const iv = setInterval(() => {
      const alive = pids.filter(p => { try { process.kill(p, 0); return true; } catch { return false; } });
      if (!alive.length || Date.now() - t0 > graceMs) {
        clearInterval(iv);
        for (const p of alive) try { process.kill(p, 'SIGKILL'); } catch {}
        resolve(alive.length);
      }
    }, 250);
  });
}

const sleep = ms => new Promise(r => setTimeout(r, ms));
let routerRestarting = false; // POST /api/laptop/router/restart in progress

/**
 * RMF only bids robots whose fleet adapter runs. When robots come up while RMF is already running, start the
 * adapters of their fleets (an adapter registers the robots that are up when it starts, so it must come after).
 */
function ensureAdapters(okRobots) {
  if (!okRobots.length || !findPids(FMS.schedule.match).length || !findPids(FMS.dispatcher.match).length) return;
  const fleets = [...new Set(okRobots.map(r => FLEET_OF[r]).filter(f => f && f in FMS))];
  for (const f of fleets)
    if (!findPids(FMS[f].match).length) {
      startFms(f);
      console.log(`[rmf] ${f} robots came up while RMF runs → started the ${f} fleet adapter`);
    }
  broadcast();
}
let fmsBusy = false;

/**
 * Robots being stopped → the fleet adapters of fleets with no other robot still online (each robot has its own fleet now; was: hiwonder only when
 * both Hiwonders are off). An adapter without robots only keeps bidding on stale state. Returns the fleets
 * whose adapter will be stopped; the stop itself runs in the background (waits for a running FMS action).
 */
function stopAdaptersFor(stopping) {
  const stillUp = r => !stopping.includes(r) && !!telemetry.robots?.[r]?.online;
  const fleets = [...new Set(stopping.map(r => FLEET_OF[r]).filter(f => f && f in FMS))]
    .filter(f => !ROBOTS.some(r => FLEET_OF[r] === f && stillUp(r)))
    .filter(f => findPids(FMS[f].match).length);
  if (!fleets.length) return [];
  (async () => {
    for (let i = 0; i < 40 && fmsBusy; i++) await sleep(500);
    try {
      const msgs = await fmsAction('stop', fleets);
      console.log(`[rmf] robots stopped (${stopping.join(', ')}) → ${msgs.join('; ')}`);
    } catch (e) {
      console.log(`[rmf] could not stop the ${fleets.join(', ')} adapter(s): ${e.message}`);
    }
  })();
  return fleets;
}

async function fmsAction(action, names) {
  if (fmsBusy) throw httpError(409, 'an FMS start/stop is already in progress');
  fmsBusy = true;
  const msgs = [];
  try {
    if (action === 'start') {
      // VDA mode: the adapters reach the robots only through the VDA 5050 bridge (talker + listener)
      if (mode === 'vda') await ensureVdaBridge();
      const order = Object.keys(FMS).filter(n => names.includes(n));
      const wantsAdapter = order.some(n => FMS[n].kind === 'adapter');
      if (site === 'map2') {
        const bad = order.filter(n => FMS[n].kind === 'adapter' && !SITE2_ADAPTERS.includes(n));
        if (bad.length) throw httpError(409, `Map 2 is set up for the ${SITE2_ADAPTERS.join(', ')} adapter only (not ${bad.join(', ')})`);
      }
      for (const n of order) {
        if (FMS[n].kind === 'adapter' && !findPids(FMS.schedule.match).length)
          throw httpError(409, 'start the traffic schedule before the fleet adapters');
        msgs.push(startFms(n) ? `${n}: started` : `${n}: already running`);
        if (FMS[n].kind === 'core' && wantsAdapter) await sleep(2500);
        broadcast();
      }
    } else {
      // stop in reverse order: adapters → dispatcher → schedule
      for (const n of Object.keys(FMS).reverse().filter(n => names.includes(n))) {
        const pids = findPids(FMS[n].match);
        if (!pids.length) continue;
        stoppedByUs.add(n);
        const killed = await stopPids(pids);
        msgs.push(`${n}: stopped${killed ? ' (forced)' : ''}`);
        broadcast();
      }
    }
  } finally {
    fmsBusy = false;
    broadcast();
  }
  return msgs;
}

// ---------------------------------------------------------------- fleet bridge (fleet_bridge.py)
// One rclpy process in the zenoh0 environment: robot telemetry + the Open-RMF task flow (stdout, JSON
// lines) and task generation / cancel commands (stdin). See the docstring in fleet_bridge.py.

const BRIDGE_PY = path.join(path.dirname(new URL(import.meta.url).pathname), 'fleet_bridge.py');
const BRIDGE_LOG = path.join(LOG_DIR, 'fleet_bridge.log');
let telemetry = { t: 0, robots: {}, bridge: 'starting' };
let rmf = { t: 0, fleets: {}, heartbeat: {}, tasks: [] };
let bridge = null;
const acks = new Map(); // command id → resolve
let cmdSeq = 0;

function startBridge() {
  if (!mode) return; // nothing to listen to until the operator chose Zenoh or VDA 5050
  if (mode !== 'vda' && !state.laptopRouter) return; // wait for the laptop Zenoh router
  if (bridge && bridge.exitCode === null) return; // avoid duplicate bridges during router polling
  const child = spawn('bash', ['-c', `${rosEnv()} && exec python3 -u ${BRIDGE_PY}`], { stdio: ['pipe', 'pipe', 'pipe'] });
  bridge = child;
  let buf = '';
  child.stdout.on('data', d => {
    buf += d;
    const lines = buf.split('\n');
    buf = lines.pop() ?? '';
    for (const line of lines) {
      if (!line) continue;
      let m;
      try {
        m = JSON.parse(line);
      } catch {
        continue;
      }
      if (m.kind === 'telemetry') {
        telemetry = { ...m, bridge: 'up' };
        sendEvent('telemetry', telemetry);
      } else if (m.kind === 'rmf') {
        rmf = m;
        sendEvent('rmf', rmf);
      } else if (m.kind === 'vdatrace') {
        sendEvent('vdatrace', m.rec);
      } else if (m.kind === 'ack') {
        acks.get(m.id)?.(m);
        acks.delete(m.id);
      }
    }
  });
  child.stderr.on('data', d => {
    fs.appendFile(BRIDGE_LOG, d, () => {});
    const msg = String(d).trim();
    if (msg && !/WARN|Warn/.test(msg)) console.error(`[bridge] ${msg.slice(0, 300)}`);
  });
  child.stdin.on('error', () => {});
  child.on('exit', code => {
    telemetry = { ...telemetry, bridge: 'down' };
    sendEvent('telemetry', telemetry);
    if (bridge === child) {
      bridge = null;
      if (mode === 'vda' || state.laptopRouter) setTimeout(startBridge, 3000); // retry only while its transport is available
    }
    console.error(`[bridge] exited (${code})`);
  });
}
const stopBridge = () => {
  const c = bridge;
  bridge = null;
  c?.kill('SIGINT');
};
for (const sig of ['SIGINT', 'SIGTERM']) process.on(sig, () => (stopBridge(), process.exit(0)));

function bridgeCommand(cmd, timeoutMs = 5000) {
  if (!bridge || telemetry.bridge !== 'up') throw httpError(503, 'fleet bridge is not running yet');
  const id = ++cmdSeq;
  return new Promise((resolve, reject) => {
    const t = setTimeout(() => {
      acks.delete(id);
      reject(httpError(504, 'fleet bridge did not answer'));
    }, timeoutMs);
    acks.set(id, m => {
      clearTimeout(t);
      m.ok ? resolve(m) : reject(httpError(400, m.error ?? 'rejected'));
    });
    bridge.stdin.write(JSON.stringify({ ...cmd, id }) + '\n');
  });
}

const restartBridge = () => {
  stopBridge();
  telemetry = { t: 0, robots: {}, bridge: 'starting' };
  sendEvent('telemetry', telemetry);
  startBridge();
};

// ---------------------------------------------------------------- VDA 5050 bridge + mode switch
// In VDA mode the laptop's fleet_vda5050_bridge (talker + listener, ~/ros2_fleet/src/vda5050_connector) must run
// before anything else can see a robot: it is the robots' only presence on the laptop graph. It is started the
// same way as rmf_vda.sh does (ros2 launch fleet_vda5050_bridge bridge.launch.py) and never twice - a second
// talker/listener would use the same MQTT client ids and kick the first off the broker.

let traceOn = false;
let traceLeaseUntil = 0;
setInterval(() => {
  if (traceOn && Date.now() > traceLeaseUntil) {
    traceOn = false;
    bridgeCommand({ cmd: 'vdatrace', on: false }).catch(() => {});
  }
}, 10_000);

// ---- VDA 5050 topic mapping for the developer view, built from the bridge's own config (single source of truth):
// every ROS topic the bridge serves on the laptop and the VDA 5050 MQTT topic it maps to, per robot and direction.
const BRIDGE_YAML = path.join(VDA_ROOT, 'laptop_side/fleet_vda5050_bridge/config/bridge.yaml');
function vdaMapping() {
  const y = (YAML.load ?? YAML.default.load)(fs.readFileSync(BRIDGE_YAML, 'utf8'));
  const iface = y.vda5050?.interface_name ?? 'uagv';
  const hb = y.ros?.heartbeat_topic ?? '/rmf_fleet_heartbeat';
  const states = y.ros?.robot_states_topic ?? '/vda5050/robot_states';
  const robots = {};
  for (const [r, c] of Object.entries(y.robots ?? {})) {
    const q = `${iface}/v2/${c.manufacturer}/${c.serial_number}`;
    const jack = !!c.jack;
    const battType = { limo_status: 'limo_msgs/msg/LimoStatus', uint16_mv: 'std_msgs/msg/UInt16 (mV)', battery_state: 'sensor_msgs/msg/BatteryState' }[c.battery?.type] ?? c.battery?.type;
    // id: matched by the UI against /vda5050/trace samples. json: fields of the VDA 5050 message used for this row.
    const in_ = [
      { id: 'tf', mqtt: `${q}/visualization`, json: ['agvPosition'], ros: '/tf', type: `tf2_msgs/msg/TFMessage (map → ${c.base_frame})`, note: 'robot pose for RMF (TF lookup) and the dashboard map' },
      { id: 'amcl', mqtt: `${q}/visualization`, json: ['agvPosition'], ros: `/${r}/amcl_pose`, type: 'geometry_msgs/msg/PoseWithCovarianceStamped', note: 'cov[0] = 1 − localizationScore (RMF covariance gate)' },
      { id: 'odom', mqtt: `${q}/visualization`, json: ['velocity'], ros: `/${r}/odom`, type: 'nav_msgs/msg/Odometry (twist only)', note: 'speed / moving / online in the dashboard' },
      { id: 'battery', mqtt: `${q}/state`, json: ['batteryState'], ros: c.battery?.topic, type: battType, note: `volts from batteryCharge % (${c.battery?.empty_v}–${c.battery?.full_v} V) if no batteryVoltage` },
      ...(jack ? [{ id: 'jack', mqtt: `${q}/state`, json: ['loads', 'information'], ros: `/${r}/jack_state`, type: 'std_msgs/msg/String (latched)', note: 'jack state for delivery tasks' }] : []),
      { id: 'result', mqtt: `${q}/state`, json: ['orderId', 'lastNodeId', 'nodeStates', 'edgeStates', 'actionStates', 'errors'], ros: `/${r}/navigate_to_pose (result, feedback)${jack ? `, /${r}/jack_up|jack_down (response; on the robot pick/drop run /${r}/shelf_pick | shelf_drop since 2026-12-14)` : ''}`, type: 'nav2_msgs/action/NavigateToPose', note: 'the talker decides SUCCEEDED / ABORTED / CANCELED from these fields' },
      { id: 'connection', mqtt: `${q}/connection`, json: ['connectionState'], ros: states, type: 'std_msgs/msg/String (JSON, 1 Hz)', note: 'online / offline of the robot link (Last Will = CONNECTIONBROKEN)' },
    ];
    const out = [
      { id: 'nav', ros: `/${r}/navigate_to_pose (goal)`, type: 'nav2_msgs/action/NavigateToPose', mqtt: `${q}/order`, json: ['orderId', 'nodes', 'edges'], note: 'one RMF leg = 2 nodes (current pose, goal) + 1 edge (maxSpeed)' },
      { id: 'cancelOrder', ros: `/${r}/navigate_to_pose (cancel)`, type: 'action_msgs/srv/CancelGoal', mqtt: `${q}/instantActions`, json: ['actions'], note: 'cancelOrder (also before every new order while one runs)' },
      { id: 'initPosition', ros: `/${r}/initialpose`, type: 'geometry_msgs/msg/PoseWithCovarianceStamped', mqtt: `${q}/instantActions`, json: ['actions'], note: 'initPosition (dashboard "Set pose")' },
      { id: 'goal_pose', ros: `/${r}/goal_pose`, type: 'geometry_msgs/msg/PoseStamped', mqtt: `${q}/order`, json: ['orderId', 'nodes', 'edges'], note: 'dashboard "Nav goal": sent as a navigate_to_pose goal → order' },
      ...(jack ? [{ id: 'jack', ros: `/${r}/jack_up | /${r}/jack_down`, type: 'std_srvs/srv/Trigger', mqtt: `${q}/order`, json: ['orderId', 'nodes'], note: 'one-node order with a pick / drop action; the robot runs it as /' + r + '/shelf_pick | shelf_drop (dock + jack)' }] : []),
      { id: 'heartbeat', ros: `${hb} (frame_id ${c.fleet})`, type: 'std_msgs/msg/Header', mqtt: `fms/v1/heartbeat/${c.fleet}`, json: ['fleet', 'seq', 'timestamp'], note: 'keeps rmf_watchdog.py on the robot released (2 Hz)' },
      { id: 'stateRequest', ros: '(bridge start-up)', type: '—', mqtt: `${q}/instantActions`, json: ['actions'], note: 'stateRequest: robot sends its full state now' },
    ];
    robots[r] = { fleet: c.fleet, mqttPrefix: q, in: in_, out };
  }
  return { robots };
}

// VDA mode: the laptop's MQTT clients (VDA 5050 bridge) start with this server and are kept running - the robots
// are invisible to everything else without them. Not during a mode switch (it stops the bridge on purpose).
// VDA_BRIDGE_AUTOSTART=0 turns this off (e.g. to run the bridge's own e2e tests, which use the same MQTT ids).
const VDA_AUTOSTART = process.env.VDA_BRIDGE_AUTOSTART !== '0';
setInterval(() => {
  if (VDA_AUTOSTART && mode === 'vda' && !modeSwitch && !vdaBridgeStarting && !findPids(VDA_BRIDGE_RE).length) {
    console.log('[vda] VDA 5050 bridge not running - starting it');
    ensureVdaBridge().catch(e => console.log(`[vda] bridge start failed: ${e.message}`));
  }
}, 10_000);

const VDA_BRIDGE_RE = /fleet_vda5050_bridge\/(talker|listener)|fleet_vda5050_bridge bridge\.launch\.py/;
const VDA_BRIDGE_LOG = path.join(LOG_DIR, 'vda_bridge.log');
let vdaBridgeStarting = false;

async function ensureVdaBridge() {
  if (mode !== 'vda' || vdaBridgeStarting || findPids(VDA_BRIDGE_RE).length) return false;
  vdaBridgeStarting = true;
  try {
    const fd = fs.openSync(VDA_BRIDGE_LOG, 'w');
    spawn('bash', ['-c', `${VDA_ENV} && exec ros2 launch fleet_vda5050_bridge bridge.launch.py`], { stdio: ['ignore', fd, fd], detached: true, cwd: LOG_DIR }).unref();
    fs.closeSync(fd);
    console.log(`[vda] started the VDA 5050 bridge (log: ${VDA_BRIDGE_LOG})`);
    // rmf_vda.sh waits for the same line: both nodes subscribed to MQTT
    for (let i = 0; i < 20 && !tail(VDA_BRIDGE_LOG, 200).lines.some(l => /subscription\(s\)/.test(l)); i++) await sleep(1000);
    return true;
  } finally {
    vdaBridgeStarting = false;
    broadcast();
  }
}

/**
 * The VDA 5050 link as the dashboard shows it: broker → laptop MQTT clients (talker = commands to the robots,
 * listener = robot data into ROS) → each robot's MQTT client (from the listener's /vda5050/robot_states, in the
 * telemetry). Talker/listener MQTT state = their last "MQTT: connected" / "MQTT: connection lost" log line.
 */
// Which processes hold an established TCP link to the broker (pid set, refreshed every 3 s). The talker/listener
// MQTT state is read from these sockets - the bridge log's last "MQTT: connected" line scrolls out of any tail
// after a long run (the dashboard then showed "not running" for a working bridge, 2026-10-14).
let mqttPids = new Set();
setInterval(async () => {
  if (mode !== 'vda') return;
  const out = await run('ss', ['-Htnp', 'state', 'established', `( dport = :${BROKER.port} )`]).catch(() => '');
  mqttPids = new Set([...String(out).matchAll(/pid=(\d+)/g)].map(m => Number(m[1])));
}, 3000);

function vdaLink() {
  const launch = findPids(/fleet_vda5050_bridge bridge\.launch\.py/);
  // the bridge log of whoever started it (this server, or rmf_vda.sh: ~/ros2_fleet/log/vda_rmf/bridge.log)
  const logFile = launch.map(pid => fdTarget(pid, 1)).find(f => f && f.startsWith('/')) ?? VDA_BRIDGE_LOG;
  const lines = tail(logFile, 600).lines;
  const node = name => {
    const pids = findPids(new RegExp(`fleet_vda5050_bridge/${name}( |$)`));
    const running = pids.length > 0;
    let mqtt = null;
    let since = null;
    for (const l of lines) {
      if (!l.includes(`vda5050_${name}]`)) continue;
      const m = l.match(/MQTT: (connected|connection lost)/);
      if (m) {
        mqtt = m[1] === 'connected' ? 'connected' : 'lost';
        since = l.match(/\[(\d{10})\.\d+\]/)?.[1] * 1000 || null;
      }
    }
    // the socket is the truth; the log only adds "since" (and "lost" while the client retries)
    if (running && pids.some(p => mqttPids.has(Number(p)))) mqtt = 'connected';
    else if (running && mqtt === 'connected') mqtt = 'lost';
    return { running, mqtt: running ? mqtt : null, since: running && mqtt === 'connected' ? since : null };
  };
  return {
    broker: state.laptopRouter,
    talker: node('talker'),
    listener: node('listener'),
    starting: vdaBridgeStarting,
    log: logFile,
    external: launch.length > 0 && logFile !== VDA_BRIDGE_LOG,
  };
}

// The docks = AMCL initial poses of the robot stacks (map frame, FLEET_KNOWLEDGE_BASE.md / VDA guide §4).
const DOCKS_MAP1 = { limo1: [0, 2.9, 180], limo2: [0, 3.75, 180], hiwonder1: [0, 4.6, 180], hiwonder2: [0, 5.4, -90], turtlebot1: [0, 6.25, 180] };
// Map 2 (temporary momap): docks charger_1..5 (limo1 dock 1 = map origin, parked facing -114 deg; the others assumed
// parked the same way, = the AMCL initial poses in each robot's map2_tmp copy)
const DOCKS_MAP2 = { limo1: [0, -0.2, -114], limo2: [-0.6016, 0.0244, -114], hiwonder1: [-1.1583, 0.2069, -109], hiwonder2: [-1.7442, 0.3927, -19.5], turtlebot1: [-2.3035, 0.6104, -114] };
const DOCK_XY_M = 0.3;
const DOCK_YAW_DEG = 30;
const ACTIVE_TASK = new Set(['queued', 'standby', 'underway', 'delayed', 'blocked']);
let modeSwitch = null; // { from, to, step, at } while a switch runs
let modeError = null; // last failed switch (shown once in the dashboard)

/**
 * Why the fleet cannot change its communication mode right now ([] = it can). A switch restarts every robot
 * stack in the other mode, and each stack starts AMCL at the robot's dock pose - so every robot that is up must
 * stand on its dock facing its initial heading, idle, with no RMF task left.
 */
// 2026-12-01: only things in progress HARD-block a mode switch. Everything about where the robots are (incl. "cannot
// see it" after a laptop restart, when the bridge is down) is a WARNING: the operator confirms in the dialog that every
// AMR is parked at its own dock (POST /api/mode {confirmParked: true}).
function switchBlockers() {
  const out = [];
  if (state.job && !state.job.endedAt) out.push(`the robot "${state.job.action}" job is still running`);
  if (fmsBusy) out.push('an RMF start/stop is in progress');
  const active = (rmf.tasks ?? []).filter(t => ACTIVE_TASK.has(t.state?.status));
  if (active.length) out.push(`${active.length} RMF task${active.length === 1 ? ' is' : 's are'} still active (${active.slice(0, 4).map(t => t.task_id ?? t.key).join(', ')}) - let them finish or cancel them`);
  return out;
}

function switchWarnings() {
  const out = [];
  if (Object.keys(rmf.estop ?? {}).length) out.push(`E-STOP engaged on ${Object.keys(rmf.estop).join(', ')} (it stays engaged after the switch)`);
  const bridgeUp = telemetry.bridge === 'up';
  for (const r of ROBOTS) {
    const t = telemetry.robots?.[r];
    const stackUp = (state.robots[r]?.status?.processes ?? 0) > 0;
    if (!t?.online) {
      if (stackUp) out.push(`${r}: its stack runs but the dashboard gets no data from it - cannot confirm it is on its dock`);
      else if (!bridgeUp && mode) out.push(`${r}: dashboard bridge is not up - cannot check where it is`);
      continue;
    }
    const d = (site === 'map2' ? DOCKS_MAP2 : DOCKS_MAP1)[r];
    const p = t.pose;
    if (!d) continue;
    if (!p) {
      out.push(`${r}: no pose (not localized)`);
      continue;
    }
    const dist = Math.hypot(p.x - d[0], p.y - d[1]);
    const yawDeg = (p.yaw * 180) / Math.PI;
    const dyaw = Math.abs(((yawDeg - d[2] + 540) % 360) - 180);
    if (dist > DOCK_XY_M) out.push(`${r}: ${dist.toFixed(2)} m away from its dock - send it home first`);
    else if (dyaw > DOCK_YAW_DEG) out.push(`${r}: on its dock but facing ${Math.round(yawDeg)}° - its initial pose is ${d[2]}°`);
    if (Math.abs(t.odom?.v ?? 0) > 0.02 || Math.abs(t.odom?.w ?? 0) > 0.05) out.push(`${r}: still moving`);
    if (t.nav && [1, 2, 3].includes(t.nav.status)) out.push(`${r}: a Nav2 goal is still active`);
  }
  return out;
}

/** Robots whose stack is up (seen by the dashboard, or the last status run found processes). */
const robotsUp = () => ROBOTS.filter(r => telemetry.robots?.[r]?.online || (state.robots[r]?.status?.processes ?? 0) > 0);

async function waitJob(job, ms) {
  const t0 = Date.now();
  while (!job.endedAt && Date.now() - t0 < ms) await sleep(500);
  if (!job.endedAt) throw new Error(`"${job.action}" of ${job.robots.join(', ')} did not finish within ${Math.round(ms / 1000)} s`);
}

async function switchMode(to) {
  const from = mode;
  modeSwitch = { from, to, step: 'starting', at: Date.now() };
  modeError = null;
  const step = text => {
    modeSwitch.step = text;
    console.log(`[mode] ${from ?? 'none'} → ${to}: ${text}`);
    broadcast();
  };
  try {
    if (from) {
      // 1) Open-RMF of the old mode (its processes live in the old ROS environment)
      const fms = Object.keys(FMS).filter(n => findPids(FMS[n].match).length);
      if (fms.length) {
        step(`stopping RMF (${fms.join(', ')})`);
        await fmsAction('stop', fms);
      }
      // 2) the robot stacks of the old mode, with the old launcher (robots stand on their docks: checked before)
      const up = robotsUp();
      if (up.length) {
        step(`stopping the ${from === 'vda' ? 'VDA 5050' : from === 'zenoh-select' ? 'Zenoh select' : 'Zenoh'} robot stacks (${up.join(', ')})`);
        await waitJob(runFleet('stop', up), 180_000);
        const left = up.filter(r => (state.robots[r]?.status?.processes ?? 0) > 0);
        if (left.length) throw new Error(`could not stop the stack on ${left.join(', ')} - see the launcher log`);
      }
      // 3) the laptop end of the old mode
      if (from === 'vda' && findPids(VDA_BRIDGE_RE).length) {
        step('stopping the VDA 5050 bridge');
        await stopPids(findPids(VDA_BRIDGE_RE));
      }
    }
    mode = to;
    writeMode(to);
    for (const r of ROBOTS) state.robots[r] = blankRobot();
    reachCache = null;
    step('restarting the dashboard bridge');
    restartBridge();
    if (to === 'vda') {
      step('starting the VDA 5050 bridge');
      await ensureVdaBridge();
    }
    await checkLaptopRouter();
    console.log(`[mode] now ${to}`);
  } catch (e) {
    modeError = { to, message: e.message, at: Date.now() };
    console.log(`[mode] switch to ${to} failed: ${e.message}`);
  } finally {
    modeSwitch = null;
    broadcast();
  }
}

function sendEvent(name, payload) {
  if (!clients.size) return;
  const data = `event: ${name}\ndata: ${JSON.stringify(payload)}\n\n`;
  for (const res of clients) res.write(data);
}

// ---------------------------------------------------------------- WMS demo tasks (wms_v2.py)

const WMS_SCRIPT = process.env.WMS_SCRIPT ?? path.join(SCRIPTS, 'tasks/wms_v2.py');
const PLACE_RE = /^[A-Za-z0-9_]+$/;

/** 2026-12-22: a pallet stands exactly ON its node pallet_N, so no robot may be sent there (limo1's lidar would hit it).
 *  Returns pallet name -> the one node connected to it (pallet_1 -> 24): a delivery stops there and limo2_fleet does
 *  the last metre with its docking program (payload_handler.py + pallet_stations.py). */
function palletPreNodes() {
  const file = site === 'map2' ? `${MAP2_DIR}/nav_graph/0.yaml` : `${ROS2_FLEET}/src/limo2_fleet/nav_graph/0.yaml`;
  const out = {};
  for (const level of Object.values(YAML.load(fs.readFileSync(file, 'utf8')).levels ?? {})) {
    const name = i => String(level.vertices[i]?.[2]?.name ?? '');
    for (const [a, b] of level.lanes) {
      if (name(a).startsWith('pallet_')) out[name(a)] = name(b);
      else if (name(b).startsWith('pallet_')) out[name(b)] = name(a);
    }
  }
  return out;
}
const noPalletDrive = p => httpError(400, `${p} is a pallet spot: no robot may drive onto it. Use a delivery task (limo2 docks from the node in front of it)`);

/** The `tasks = [ ("task1", ["3"]), … ]` list of wms_v2.py, read fresh each time so edits show up. */
function wmsDemoTasks() {
  const text = fs.readFileSync(WMS_SCRIPT, 'utf8');
  const block = text.match(/^\s*tasks\s*=\s*\[([\s\S]*?)^\s*\]/m)?.[1] ?? '';
  return [...block.matchAll(/\(\s*"([^"]+)"\s*,\s*\[([^\]]*)\]\s*\)/g)].map(m => ({
    prefix: m[1],
    places: [...m[2].matchAll(/"([^"]+)"/g)].map(p => p[1]),
  }));
}

function checkTasks(list) {
  if (!Array.isArray(list) || !list.length) throw httpError(400, 'no tasks');
  if (list.length > 50) throw httpError(400, 'at most 50 tasks per batch');
  const NAME_RE = /^[A-Za-z0-9_.-]{1,40}$/;
  const pre = palletPreNodes();
  return list.map(t => {
    const places = Array.isArray(t.places) ? t.places.map(String) : [];
    const prefix = String(t.prefix ?? 'task');
    if (!places.length || !places.every(p => PLACE_RE.test(p))) throw httpError(400, `bad places: ${JSON.stringify(t.places)}`);
    if (!/^[A-Za-z0-9]{1,24}$/.test(prefix)) throw httpError(400, `bad prefix: ${prefix}`);
    if (t.kind === 'delivery') {
      // places = [pick-up, drop-off]; payload + handler go into the RMF delivery request (fleet_bridge.py)
      // No handler / quantity from the dashboard: the item type picks the fleet, the winner uses its own
      // mechanism (limo2_fleet payload_handler serves loads addressed to its fleet). Quantity is always 1.
      const sku = String(t.payload?.sku ?? '');
      const quantity = Number(t.payload?.quantity ?? 1);
      const handler = String(t.handler ?? '');
      if (places.length !== 2) throw httpError(400, 'a delivery needs exactly 2 places: pick-up and drop-off');
      if (places[0] === places[1]) throw httpError(400, 'pick-up and drop-off must be different nodes');
      if (!NAME_RE.test(sku)) throw httpError(400, `bad payload sku: ${sku}`);
      if (!Number.isInteger(quantity) || quantity < 1 || quantity > 10) throw httpError(400, `bad quantity: ${quantity}`);
      if (handler && !NAME_RE.test(handler)) throw httpError(400, `bad handler: ${handler}`);
      const stops = places.map(p => pre[p] ?? p);
      if (stops[0] === stops[1]) throw httpError(400, 'pick-up and drop-off use the same node in front of the pallet');
      return { prefix, kind: 'delivery', places: stops, payload: { sku, quantity }, handler };
    }
    const onPallet = places.find(p => p in pre);
    if (onPallet) throw noPalletDrive(onPallet);
    return { prefix, places };
  });
}

// ---------------------------------------------------------------- developer terminals (live logs)
// Every process of the system as a live terminal: laptop processes from their log files, robot stack logs
// (robot_zenoh.sh writes <workspace>/zenoh_logs/{router,hw,nav,watchdog}.log) over SSH with tail -F.

const ROBOT_LOGS = { router: 'Zenoh router', hw: 'Bringup (drivers)', nav: 'Navigation (Nav2)', watchdog: 'RMF watchdog' };
// robot_vda.sh writes <workspace>/vda_logs/{hw,nav,watchdog,payload,shelf_ops,vda5050,buzzer}.log
const ROBOT_LOGS_VDA = { vda5050: 'VDA 5050 node', hw: 'Bringup (drivers)', nav: 'Navigation (Nav2)', watchdog: 'RMF watchdog', payload: 'Payload (jack) server', shelf_ops: 'Shelf pick/drop (limo2)', buzzer: 'Obstacle buzzer' };
const robotLogs = () => (mode === 'vda' ? ROBOT_LOGS_VDA : ROBOT_LOGS);
const robotLogDir = () => (mode === 'vda' ? 'vda_logs' : 'zenoh_logs');
const USER_OF = readAssoc('USER');
const CTR_OF = readAssoc('CTR');
const WS_OF = readAssoc('WS');
const MAX_STREAMS = 12;
let streams = 0;

function latestJobLog() {
  try {
    const f = fs.readdirSync(LOG_DIR).filter(n => /^fleet_(start|stop|status)_.*\.log$/.test(n) && !/FAKE/.test(n));
    f.sort((a, b) => fs.statSync(path.join(LOG_DIR, b)).mtimeMs - fs.statSync(path.join(LOG_DIR, a)).mtimeMs);
    return f.length ? path.join(LOG_DIR, f[0]) : null;
  } catch {
    return null;
  }
}

function logSources() {
  const laptop = [
    { id: 'laptop:launcher', label: `Fleet launcher (${path.basename(fleetScript())})`, file: latestJobLog() },
    mode === 'vda'
      ? { id: 'laptop:vdabridge', label: 'VDA 5050 bridge (talker + listener)', file: VDA_BRIDGE_LOG }
      : { id: 'laptop:zenohd', label: 'Laptop Zenoh router', file: path.join(HOME, 'robust_zenohd.log') },
    ...Object.entries(FMS).map(([n, c]) => ({ id: `laptop:${n}`, label: c.kind === 'core' ? c.label : `${c.label} (RMF)`, file: fmsLog(n) })),
    { id: 'laptop:bridge', label: 'Dashboard fleet bridge', file: BRIDGE_LOG },
  ].map(x => ({ ...x, group: 'Laptop', available: !!x.file && fs.existsSync(x.file) }));
  const robots = ROBOTS.flatMap(r =>
    Object.entries(robotLogs()).map(([k, label]) => ({ id: `robot:${r}:${k}`, label, group: r, available: !!(WS_OF[r] && USER_OF[r]) })),
  );
  return [...laptop, ...robots].map(({ file, ...rest }) => rest);
}

const stripAnsi = t => t.replace(/\x1b\[[0-9;]*[A-Za-z]/g, '');

/** Streams one source to an SSE response: `lines` events (batched) and `status` events. */
function streamLog(source, req, res) {
  const send = (event, data) => res.write(`event: ${event}\ndata: ${JSON.stringify(data)}\n\n`);
  let pending = [];
  const flush = setInterval(() => {
    if (pending.length) send('lines', { lines: pending.splice(0, 2000) });
  }, 200);
  const cleanup = [];
  req.on('close', () => {
    clearInterval(flush);
    cleanup.forEach(f => f());
    streams--;
  });
  streams++;
  const push = text => {
    const lines = stripAnsi(text).split('\n');
    for (const l of lines) if (l) pending.push(l);
    if (pending.length > 5000) pending.splice(0, pending.length - 5000);
  };

  if (source.startsWith('laptop:')) {
    const name = source.slice(7);
    const file = name === 'launcher' ? latestJobLog() : name === 'zenohd' ? path.join(HOME, 'robust_zenohd.log') : name === 'vdabridge' ? VDA_BRIDGE_LOG : name === 'bridge' ? BRIDGE_LOG : name in FMS ? fmsLog(name) : null;
    if (!file) return send('status', { state: 'error', message: 'unknown source' });
    let pos = 0;
    let partial = '';
    const read = first => {
      let st;
      try {
        st = fs.statSync(file);
      } catch {
        return send('status', { state: 'waiting', message: `${file} does not exist yet` });
      }
      if (st.size < pos) {
        pos = 0; // file was recreated (process restarted)
        push('──── log restarted ────');
      }
      if (first) pos = Math.max(0, st.size - 64 * 1024); // last 64 kB as history
      if (st.size === pos) return;
      const fd = fs.openSync(file, 'r');
      const buf = Buffer.alloc(Math.min(st.size - pos, 4 * 1024 * 1024));
      fs.readSync(fd, buf, 0, buf.length, pos);
      fs.closeSync(fd);
      pos += buf.length;
      let text = partial + buf.toString('utf8');
      if (first && pos > buf.length) text = text.slice(text.indexOf('\n') + 1); // drop the cut first line
      const cut = text.lastIndexOf('\n');
      partial = text.slice(cut + 1);
      push(text.slice(0, cut + 1));
    };
    send('status', { state: 'live', message: file });
    read(true);
    const iv = setInterval(() => read(false), 400);
    cleanup.push(() => clearInterval(iv));
    return;
  }

  const m = source.match(/^robot:([A-Za-z0-9_]+):(\w+)$/);
  if (!m || !ROBOTS.includes(m[1]) || !(m[2] in robotLogs())) return send('status', { state: 'error', message: 'unknown source' });
  const [, robot, log] = m;
  if (!WS_OF[robot] || !USER_OF[robot]) return send('status', { state: 'error', message: `${robot} is not in fleet_common.sh` });
  send('status', { state: 'connecting', message: `finding ${robot} on the Fleet Wi-Fi…` });
  reach()
    .then(rep => {
      const ip = rep.robots[robot]?.ip;
      if (!ip) return send('status', { state: 'error', message: `${robot} is not on the Fleet Wi-Fi (powered off?)` });
      const file = `${WS_OF[robot]}/${robotLogDir()}/${log}.log`;
      // tail -F follows the file across stack restarts (robot_zenoh.sh deletes and recreates its logs)
      const tailCmd = `timeout 3600 tail -n 300 -F ${file}`;
      const remote = CTR_OF[robot] && CTR_OF[robot] !== 'native' ? `docker exec ${CTR_OF[robot]} ${tailCmd}` : tailCmd;
      const child = spawn('bash', ['-c', 'source "$1"; load_credentials >/dev/null 2>&1; rsh "$2" "$3" "$4"', '_', FLEET_COMMON, robot, ip, remote], {
        stdio: ['ignore', 'pipe', 'pipe'],
      });
      send('status', { state: 'live', message: `${USER_OF[robot]}@${ip}:${file}` });
      let partial = '';
      child.stdout.on('data', d => {
        const text = partial + d;
        const cut = text.lastIndexOf('\n');
        partial = text.slice(cut + 1);
        push(text.slice(0, cut + 1));
      });
      child.stderr.on('data', d => {
        const t = String(d).trim();
        if (/No such file|cannot open|has become inaccessible/.test(t)) send('status', { state: 'waiting', message: `${file} does not exist yet — stack not started?` });
        else if (/has appeared|following new file/.test(t)) send('status', { state: 'live', message: `${USER_OF[robot]}@${ip}:${file}` });
        else if (t) push(`[ssh] ${t}`);
      });
      child.on('exit', code => send('status', { state: 'ended', message: `connection closed (${code})` }));
      cleanup.push(() => child.kill('SIGTERM'));
    })
    .catch(e => send('status', { state: 'error', message: e.message }));
}

// ---------------------------------------------------------------- saved task sets (task composer)
// A set = a name + node names, sent either as one patrol task per node ("each") or as ONE patrol task that
// visits all nodes in order ("route", one robot). Stored on the laptop so every browser sees the same sets.

const PRESETS_FILE = path.join(ROS2_FLEET, 'dashboard_data/task_presets.json');
function readPresets() {
  try {
    return JSON.parse(fs.readFileSync(PRESETS_FILE, 'utf8')).presets ?? [];
  } catch {
    return [];
  }
}
function writePresets(list) {
  fs.mkdirSync(path.dirname(PRESETS_FILE), { recursive: true });
  const tmp = `${PRESETS_FILE}.tmp`;
  fs.writeFileSync(tmp, JSON.stringify({ presets: list }, null, 2));
  fs.renameSync(tmp, PRESETS_FILE); // atomic: a crash never leaves half a file
}
function checkPreset(b) {
  const name = String(b.name ?? '').trim();
  const kind = b.kind === 'route' ? 'route' : b.kind === 'each' ? 'each' : null;
  const places = Array.isArray(b.places) ? b.places.map(String) : [];
  if (!/^[\p{L}\p{N} _.,()#+-]{1,60}$/u.test(name)) throw httpError(400, 'name: 1-60 letters, digits, spaces or _.,()#+-');
  if (!kind) throw httpError(400, 'kind must be "each" or "route"');
  if (!places.length || !places.every(p => PLACE_RE.test(p))) throw httpError(400, `bad places: ${JSON.stringify(b.places)}`);
  const palletSpots = palletPreNodes();
  const onPallet = places.find(p => p in palletSpots);
  if (onPallet) throw noPalletDrive(onPallet);
  if (kind === 'each' && places.length > 50) throw httpError(400, 'at most 50 tasks per set (RMF batch limit)');
  if (kind === 'route' && places.length > 100) throw httpError(400, 'at most 100 stops in one route');
  return { name, kind, places };
}

// ---------------------------------------------------------------- log recorder (Developer → Save logs)
// From the moment this server starts, everything the Developer terminals can show is also appended to a
// recording folder: the laptop logs (launcher jobs, Zenoh router, RMF processes, bridge) and - over SSH, for
// every robot that is on the Fleet Wi-Fi - the robot stack logs (router, bringup, Nav2, watchdog).
// "Save logs" packs the recording (+ the current laptop log files) into one .tar.gz.

const REC_ROOT = path.join(LOG_DIR, 'recordings');
const SAVED_DIR = path.join(LOG_DIR, 'saved_logs');
const REC_MAX_BYTES = 50 * 1024 * 1024; // per recorded file; chatty logs stop being recorded at 50 MB
const rec = { dir: null, since: null, files: {}, robots: {}, laptop: new Map() };

function recWrite(name, text) {
  if (!text) return;
  const f = (rec.files[name] ??= { bytes: 0, full: false });
  if (f.full) return;
  if (f.bytes + text.length > REC_MAX_BYTES) {
    text = `${text.slice(0, Math.max(0, REC_MAX_BYTES - f.bytes))}\n──── recording of this log stopped at the 50 MB limit ────\n`;
    f.full = true;
  }
  f.bytes += Buffer.byteLength(text);
  try {
    fs.appendFileSync(path.join(rec.dir, name), text);
  } catch {}
}

/** Laptop files to record: fixed logs + every launcher job log (a new file per start/stop/status job). */
function recLaptopFiles() {
  const fixed = [
    ['laptop_zenoh_router.log', path.join(HOME, 'robust_zenohd.log')],
    ...Object.keys(FMS).map(n => [`laptop_rmf_${n}.log`, fmsLog(n)]),
    ['laptop_dashboard_bridge.log', BRIDGE_LOG],
    ['laptop_vda5050_bridge.log', VDA_BRIDGE_LOG],
  ];
  let jobs = [];
  try {
    jobs = fs.readdirSync(LOG_DIR).filter(n => /^fleet_(start|stop|status)_.*\.log$/.test(n)).map(n => ['laptop_launcher_jobs.log', path.join(LOG_DIR, n)]);
  } catch {}
  return [...fixed, ...jobs];
}
function recLaptopTick() {
  for (const [name, file] of recLaptopFiles()) {
    let st;
    try {
      st = fs.statSync(file);
    } catch {
      continue;
    }
    let t = rec.laptop.get(file);
    if (!t) {
      // files that existed before the dashboard started: record from their current end (their old part is
      // added as a full copy when saving); files created later: from their start
      t = { pos: st.mtimeMs < rec.since ? st.size : 0, partial: '' };
      rec.laptop.set(file, t);
      if (name === 'laptop_launcher_jobs.log' && t.pos === 0) recWrite(name, `\n════ ${path.basename(file)} ════\n`);
    }
    if (st.size < t.pos) {
      t.pos = 0; // recreated (process restarted)
      recWrite(name, `──── ${path.basename(file)} restarted ────\n`);
    }
    if (st.size === t.pos) continue;
    try {
      const fd = fs.openSync(file, 'r');
      const buf = Buffer.alloc(Math.min(st.size - t.pos, 8 * 1024 * 1024));
      fs.readSync(fd, buf, 0, buf.length, t.pos);
      fs.closeSync(fd);
      t.pos += buf.length;
      recWrite(name, stripAnsi(buf.toString('utf8')));
    } catch {}
  }
}

const onFleetSubnet = () => Object.values(os.networkInterfaces()).flat().some(a => a?.family === 'IPv4' && a.address.startsWith(`${SUBNET}.`));

/** Robots: one SSH tail of all four stack logs per robot; retried every 30 s while a robot is off. */
let recSearching = false;
async function recRobotsTick() {
  const want = ROBOTS.filter(r => WS_OF[r] && USER_OF[r] && rec.robots[r]?.state !== 'recording');
  for (const r of ROBOTS) if (!WS_OF[r] || !USER_OF[r]) rec.robots[r] = { state: 'not in fleet_common.sh' };
  if (!want.length || recSearching) return;
  // never sweep 192.168.0.0/24 from another network (e.g. the college Wi-Fi)
  if (!onFleetSubnet()) {
    for (const r of want) rec.robots[r] = { state: 'waiting: laptop not on the Fleet Wi-Fi' };
    return;
  }
  recSearching = true;
  try {
    const rep = await reach();
    for (const r of want) {
      const ip = rep.robots[r]?.ip;
      if (!ip) {
        rec.robots[r] = { state: 'waiting: not on the Fleet Wi-Fi' };
        continue;
      }
      // both launchers' log folders: whichever mode runs, its files are followed (tail -F waits for missing ones)
      const files = [...Object.keys(ROBOT_LOGS).map(k => `${WS_OF[r]}/zenoh_logs/${k}.log`), ...Object.keys(ROBOT_LOGS_VDA).map(k => `${WS_OF[r]}/vda_logs/${k}.log`)].join(' ');
      const tailCmd = `timeout 21600 tail -n 0 -q -F -v ${files}`;
      const remote = CTR_OF[r] && CTR_OF[r] !== 'native' ? `docker exec ${CTR_OF[r]} ${tailCmd}` : tailCmd;
      const child = spawn('bash', ['-c', 'source "$1"; load_credentials >/dev/null 2>&1; rsh "$2" "$3" "$4"', '_', FLEET_COMMON, r, ip, remote], {
        stdio: ['ignore', 'pipe', 'ignore'],
      });
      rec.robots[r] = { state: 'recording', ip, since: Date.now() };
      let cur = 'stack';
      let partial = '';
      child.stdout.on('data', d => {
        const text = partial + d;
        const cut = text.lastIndexOf('\n');
        partial = text.slice(cut + 1);
        for (const line of text.slice(0, cut + 1).split('\n')) {
          const m = line.match(/^==> .*\/(zenoh|vda)_logs\/(\w+)\.log <==$/); // tail -v header: which file follows
          if (m) cur = m[1] === 'vda' ? `vda_${m[2]}` : m[2];
          else if (line) recWrite(`${r}_${cur}.log`, `${stripAnsi(line)}\n`);
        }
      });
      child.on('exit', () => {
        rec.robots[r] = { state: 'reconnecting (SSH closed)' };
      });
    }
  } catch (e) {
    for (const r of want) rec.robots[r] = { state: `waiting: ${e.message}` };
  } finally {
    recSearching = false;
  }
}

function recStart() {
  rec.since = Date.now();
  rec.dir = path.join(REC_ROOT, `session_${new Date(rec.since).toISOString().replace(/[:.]/g, '-').slice(0, 19)}`);
  fs.mkdirSync(rec.dir, { recursive: true });
  setInterval(recLaptopTick, 1000);
  recRobotsTick();
  setInterval(recRobotsTick, 30_000);
  console.log(`recording terminal logs to ${rec.dir}`);
}

function savedList() {
  try {
    return fs
      .readdirSync(SAVED_DIR)
      .filter(n => /^fleet_logs_[\w-]+\.tar\.gz$/.test(n))
      .map(n => ({ name: n, bytes: fs.statSync(path.join(SAVED_DIR, n)).size, at: fs.statSync(path.join(SAVED_DIR, n)).mtimeMs }))
      .sort((a, b) => b.at - a.at)
      .slice(0, 10);
  } catch {
    return [];
  }
}
function recStatus() {
  const files = Object.entries(rec.files).map(([name, f]) => ({ name, bytes: f.bytes, full: f.full }));
  return { dir: rec.dir, since: rec.since, totalBytes: files.reduce((a, f) => a + f.bytes, 0), files, robots: rec.robots, saved: savedList(), savedDir: SAVED_DIR };
}
async function recSave() {
  recLaptopTick(); // flush what is new
  // full copies of the current laptop logs (also the part written before the dashboard started)
  const cur = path.join(rec.dir, 'current_laptop_log_files');
  fs.mkdirSync(cur, { recursive: true });
  for (const [, file] of recLaptopFiles()) try { fs.copyFileSync(file, path.join(cur, path.basename(file))); } catch {}
  fs.writeFileSync(path.join(rec.dir, 'README.txt'),
    `Fleet dashboard log recording\nrecording since: ${new Date(rec.since).toString()}\nsaved:           ${new Date().toString()}\n` +
    `robots: ${JSON.stringify(rec.robots, null, 1)}\n\nlaptop_*.log = laptop processes since the dashboard started; <robot>_<log>.log = robot stack logs\n` +
    `(only while the robot was on the Fleet Wi-Fi); current_laptop_log_files/ = full copies at save time.\n`);
  fs.mkdirSync(SAVED_DIR, { recursive: true });
  const name = `fleet_logs_${new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19)}.tar.gz`;
  const out = path.join(SAVED_DIR, name);
  const code = await new Promise(resolve => {
    const t = spawn('tar', ['-czf', out, '-C', REC_ROOT, path.basename(rec.dir)], { stdio: 'ignore' });
    t.on('exit', resolve);
    t.on('error', () => resolve(-1));
  });
  if (code !== 0) throw httpError(500, `tar failed (${code})`);
  return { name, path: out, bytes: fs.statSync(out).size };
}

// ---------------------------------------------------------------- HTTP + SSE

const clients = new Set();
const snapshot = () => ({
  robots: state.robots,
  stages: stagesNow(),
  job: state.job,
  laptopRouter: state.laptopRouter,
  fms: fmsStatus(),
  fmsBusy,
  mode,
  modeSwitch,
  modeError,
  site,
  modeBlockers: mode && !modeSwitch ? switchBlockers() : [],
  modeWarnings: mode && !modeSwitch ? switchWarnings() : [],
  vda: mode === 'vda' ? vdaLink() : null,
  stepRobots: mode === 'vda' ? VDA_STEP_ROBOTS : [],
  at: Date.now(),
});

let pending = false;
function broadcast() {
  if (pending) return;
  pending = true;
  setTimeout(() => {
    pending = false;
    if (!clients.size) return;
    const data = `event: state\ndata: ${JSON.stringify(snapshot())}\n\n`;
    for (const res of clients) res.write(data);
  }, 100);
}
setInterval(() => checkLaptopRouter().then(up => {
  if (up || mode === 'vda') startBridge();
  broadcast();
}), 5000);
setInterval(broadcast, 2000); // FMS process state + adapter logs change on their own

function httpError(status, message) {
  return Object.assign(new Error(message), { status });
}

async function body(req) {
  let s = '';
  for await (const chunk of req) {
    s += chunk;
    if (s.length > 20_000) throw httpError(413, 'body too large');
  }
  return s ? JSON.parse(s) : {};
}

function pickRobots(list) {
  const robots = Array.isArray(list) && list.length ? list : ROBOTS;
  const bad = robots.filter(r => !ROBOTS.includes(r));
  if (bad.length) throw httpError(400, `unknown robot(s): ${bad.join(', ')}`);
  return robots;
}
function pickFms(list) {
  const names = Array.isArray(list) && list.length ? list : Object.keys(FMS);
  const bad = names.filter(n => !(n in FMS));
  if (bad.length) throw httpError(400, `unknown FMS component(s): ${bad.join(', ')}`);
  return names;
}

function isLocal(req) {
  // The Vite proxy APPENDS the real client address, so only the last entry can be trusted.
  const fwd = String(req.headers['x-forwarded-for'] ?? '').split(',').pop()?.trim();
  const addr = fwd || req.socket.remoteAddress || '';
  return ['127.0.0.1', '::1', '::ffff:127.0.0.1', LAPTOP_ROUTER.host, `::ffff:${LAPTOP_ROUTER.host}`].includes(addr);
}

const server = http.createServer(async (req, res) => {
  const send = (code, obj) => {
    res.writeHead(code, { 'content-type': 'application/json' });
    res.end(JSON.stringify(obj));
  };
  try {
    const url = new URL(req.url ?? '/', 'http://x');
    const route = `${req.method} ${url.pathname}`;
    if (req.method !== 'GET' && !ALLOW_LAN && !isLocal(req))
      throw httpError(403, 'control actions are only allowed from the hub laptop (set CONTROL_ALLOW_LAN=1 to allow the LAN)');

    // robots / RMF can only be driven once a communication mode is chosen, and not while it changes
    if (req.method === 'POST' && /^\/api\/(amr|fms|tasks|robot|jack|estop)\//.test(`${url.pathname}/`)) {
      if (!mode) throw httpError(409, 'choose the communication mode first (Zenoh or VDA 5050, top left)');
      if (modeSwitch) throw httpError(409, `switching to ${modeSwitch.to === 'vda' ? 'VDA 5050' : 'Zenoh'} mode: ${modeSwitch.step}`);
    }

    switch (route) {
      case 'POST /api/mode': {
        const mb = await body(req);
        const to = String(mb.mode ?? '');
        if (!MODES.includes(to)) throw httpError(400, 'mode must be "zenoh", "zenoh-select" or "vda"');
        if (modeSwitch) throw httpError(409, `already switching to ${modeSwitch.to}`);
        if (to === mode) return send(200, { mode, text: 'already in this mode' });
        if (to === 'vda' && !fs.existsSync(VDA_SCRIPT)) throw httpError(400, `VDA 5050 launcher not found: ${VDA_SCRIPT}`);
        if (mode) {
          const why = switchBlockers();
          if (why.length) throw httpError(409, `Cannot switch yet: ${why.join('; ')}`);
          if (mb.confirmParked !== true)
            throw httpError(409, 'Confirm that every AMR is parked at its own dock (confirmParked) before switching');
        }
        const text = mode ? `Switching to ${to === 'vda' ? 'VDA 5050' : 'Zenoh'} mode…` : `${to === 'vda' ? 'VDA 5050' : 'Zenoh'} mode selected`;
        switchMode(to); // runs in the background; progress in the state stream (modeSwitch)
        return send(202, { mode: to, text });
      }
      case 'POST /api/laptop/router/restart': {
        // 2026-12-01: restart the laptop hub (robust_zenohd.sh + rmw_zenohd) and reconnect the dashboard bridge.
        // Robots keep their own routers and re-link by themselves; their watchdogs may halt them for a few seconds.
        if (mode === 'vda') throw httpError(409, 'VDA 5050 mode uses the MQTT broker, not the Zenoh router');
        if (state.job && !state.job.endedAt) throw httpError(409, `the robot "${state.job.action}" job is still running`);
        if (routerRestarting) throw httpError(409, 'the laptop router is already restarting');
        // 2026-12-01: restarting the hub while robot routers are linked makes them ALL reconnect at once and re-send every
        // declaration; that burst jammed the new hub (all 4 robots "Unable to push ... Closing transport"). Only allowed
        // with no robot stack running: stop the robots, restart the router, then start the robots one by one.
        const linked = robotsUp();
        if (linked.length) throw httpError(409, `stop the robot stacks first (${linked.join(', ')}) - restarting the hub while robots are linked jams it; then start the robots one by one`);
        routerRestarting = true;
        try {
          const sup = findPids(/robust_zenohd\.sh/);
          if (sup.length) await stopPids(sup, 3000);
          const zd = findPids(/(^|\/)rmw_zenohd( |$)/);
          if (zd.length) await stopPids(zd, 5000);
          const script = path.join(SCRIPTS, 'zenoh/robust_zenohd.sh');
          spawn('setsid', [script], { stdio: 'ignore', detached: true, cwd: path.dirname(script) }).unref();
          let up = false;
          for (let i = 0; i < 30 && !up; i++) { await sleep(500); up = await checkLaptopRouter(); }
          if (!up) throw httpError(500, 'laptop router did not come back within 15 s - see ~/robust_zenohd.log');
          restartBridge();
          reachCache = null;
          broadcast();
          return send(200, { text: `Laptop router restarted (stopped ${sup.length + zd.length} process${sup.length + zd.length === 1 ? '' : 'es'}); dashboard bridge reconnecting` });
        } finally {
          routerRestarting = false;
        }
      }
      case 'POST /api/vda/bridge': {
        // VDA mode: start the laptop's VDA 5050 bridge (talker + listener) if it is not running
        if (mode !== 'vda') throw httpError(409, 'only in VDA 5050 mode');
        if (findPids(VDA_BRIDGE_RE).length) return send(200, { text: 'VDA 5050 bridge already running' });
        await ensureVdaBridge();
        return send(200, { text: findPids(VDA_BRIDGE_RE).length ? 'VDA 5050 bridge started' : `VDA 5050 bridge did not start - see ${VDA_BRIDGE_LOG}` });
      }
      case 'GET /api/vda/mapping':
        return send(200, vdaMapping());
      case 'POST /api/vda/trace': {
        // developer view: live JSON <-> ROS conversion samples. A lease: the open view renews it every 20 s; it
        // switches itself off 60 s after the last renewal, so the bridge never samples for nobody.
        if (mode !== 'vda') throw httpError(409, 'only in VDA 5050 mode');
        const on = !!(await body(req)).on;
        traceLeaseUntil = on ? Date.now() + 60_000 : 0;
        await bridgeCommand({ cmd: 'vdatrace', on });
        traceOn = on;
        return send(200, { text: `VDA 5050 conversion trace ${on ? 'on' : 'off'}` });
      }
      case 'GET /api/system':
        return send(200, snapshot());
      case 'GET /api/system/events': {
        res.writeHead(200, { 'content-type': 'text/event-stream', 'cache-control': 'no-cache', connection: 'keep-alive' });
        res.write(`event: state\ndata: ${JSON.stringify(snapshot())}\n\n`);
        res.write(`event: telemetry\ndata: ${JSON.stringify(telemetry)}\n\n`);
        res.write(`event: rmf\ndata: ${JSON.stringify(rmf)}\n\n`);
        clients.add(res);
        const ping = setInterval(() => res.write(': ping\n\n'), 15000);
        req.on('close', () => {
          clearInterval(ping);
          clients.delete(res);
        });
        return;
      }
      case 'GET /api/logs/sources':
        return send(200, { sources: logSources() });
      case 'GET /api/logs/stream': {
        // reading robots over SSH: only for the hub laptop itself (like the start/stop actions)
        if (!ALLOW_LAN && !isLocal(req)) throw httpError(403, 'live terminals are only available on the hub laptop');
        if (streams >= MAX_STREAMS) throw httpError(429, `at most ${MAX_STREAMS} terminals at once`);
        res.writeHead(200, { 'content-type': 'text/event-stream', 'cache-control': 'no-cache', connection: 'keep-alive' });
        const ping = setInterval(() => res.write(': ping\n\n'), 15000);
        req.on('close', () => clearInterval(ping));
        streamLog(url.searchParams.get('source') ?? '', req, res);
        return;
      }
      case 'GET /api/logs/recording':
        return send(200, recStatus());
      case 'POST /api/logs/save': {
        if (!ALLOW_LAN && !isLocal(req)) throw httpError(403, 'saving logs is only available on the hub laptop');
        const saved = await recSave();
        return send(200, { ...saved, text: `Logs saved: ${saved.path}` });
      }
      case 'GET /api/logs/download': {
        if (!ALLOW_LAN && !isLocal(req)) throw httpError(403, 'log downloads are only available on the hub laptop');
        const name = url.searchParams.get('file') ?? '';
        if (!/^fleet_logs_[\w-]+\.tar\.gz$/.test(name)) throw httpError(400, 'bad file name');
        const file = path.join(SAVED_DIR, name);
        if (!fs.existsSync(file)) throw httpError(404, 'no such saved log');
        res.writeHead(200, { 'content-type': 'application/gzip', 'content-disposition': `attachment; filename="${name}"`, 'content-length': fs.statSync(file).size });
        fs.createReadStream(file).pipe(res);
        return;
      }
      case 'GET /api/presets':
        return send(200, { presets: readPresets() });
      case 'POST /api/presets': {
        const p = checkPreset(await body(req));
        const list = readPresets().filter(x => x.name.toLowerCase() !== p.name.toLowerCase()); // same name = replace
        const saved = { id: `set_${Date.now().toString(36)}`, ...p, savedAt: Date.now() };
        writePresets([...list, saved]);
        return send(200, { preset: saved, text: `Saved "${p.name}" (${p.kind === 'each' ? `${p.places.length} tasks` : `1 task, ${p.places.length} stops`})` });
      }
      case 'POST /api/presets/delete': {
        const b = await body(req);
        const list = readPresets();
        const next = list.filter(x => x.id !== String(b.id ?? ''));
        if (next.length === list.length) throw httpError(404, 'no such set');
        writePresets(next);
        return send(200, { text: 'Set deleted' });
      }
      case 'GET /api/telemetry':
        return send(200, telemetry);
      case 'GET /api/rmf':
        return send(200, rmf);
      case 'GET /api/wms/demo':
        return send(200, { script: WMS_SCRIPT, tasks: wmsDemoTasks() });
      case 'POST /api/tasks/submit': {
        const b = await body(req);
        const tasks = checkTasks(b.tasks);
        const origin = b.origin === 'demo' ? 'demo' : 'operator';
        const ack = await bridgeCommand({ cmd: 'submit', origin, tasks });
        return send(200, { request_ids: ack.request_ids });
      }
      case 'POST /api/robot/initialpose':
      case 'POST /api/robot/goal':
      case 'POST /api/robot/cancel_goal': {
        const b = await body(req);
        const robot = String(b.robot ?? '');
        if (!ROBOTS.includes(robot)) throw httpError(400, 'unknown robot');
        const cmd = url.pathname.split('/').pop();
        const num = k => {
          const v = Number(b[k]);
          if (!Number.isFinite(v)) throw httpError(400, `bad ${k}`);
          return v;
        };
        const args = cmd === 'cancel_goal' ? {} : { x: num('x'), y: num('y'), yaw: num('yaw') };
        const ack = await bridgeCommand({ cmd, robot, ...args });
        return send(200, { text: ack.text });
      }
      case 'POST /api/jack': {
        // limo2 screw jack (jack_server.py): jog_up/jog_down keep-alives while a button is held, jog_stop,
        // full up/down sequences, mark_down/mark_up after a person checked the jack. Local browsers only.
        const b = await body(req);
        const robot = String(b.robot ?? '');
        const action = String(b.action ?? '');
        if (!['limo2'].includes(robot)) throw httpError(400, 'robot has no jack');
        if (!['jog_up', 'jog_down', 'jog_stop', 'up', 'down', 'mark_down', 'mark_up', 'home'].includes(action)) throw httpError(400, 'bad jack action');
        // full sequences can take ~7 s (settle wait + 3.5 s move): give the bridge time to answer
        const ack = await bridgeCommand({ cmd: 'jack', robot, action }, ['up', 'down'].includes(action) ? 15000 : 5000);
        return send(200, { text: ack.text });
      }
      case 'POST /api/estop':
      case 'POST /api/estop/release': {
        const b = await body(req);
        const robots = Array.isArray(b.robots) && b.robots.length ? pickRobots(b.robots) : [];
        const ack = await bridgeCommand({ cmd: url.pathname.endsWith('release') ? 'release' : 'estop', robots });
        return send(200, { text: ack.text });
      }
      case 'POST /api/tasks/cancel': {
        const b = await body(req);
        const ids = Array.isArray(b.task_ids) ? b.task_ids.map(String).filter(t => /^[\w.:-]{1,80}$/.test(t)) : [];
        if (!ids.length) throw httpError(400, 'no task ids');
        const ack = await bridgeCommand({ cmd: 'cancel', task_ids: ids });
        return send(200, { count: ack.count });
      }
      case 'GET /api/amr/reach':
        return send(200, await reach());
      case 'POST /api/amr/start':
      case 'POST /api/amr/stop':
      case 'POST /api/amr/status': {
        const b = await body(req);
        const action = url.pathname.split('/').pop();
        const robots = pickRobots(b.robots);
        if (action === 'start' && site === 'map2') {
          const bad = robots.filter(r => !SITE2_ROBOTS.includes(r));
          if (bad.length) throw httpError(409, `Map 2 is set up for ${SITE2_ROBOTS.join(', ')} only (not ${bad.join(', ')})`);
        }
        // VDA mode: the robots' data reaches the dashboard only through the laptop's VDA 5050 bridge
        if (action === 'start' && mode === 'vda') await ensureVdaBridge();
        const job = runFleet(action, robots);
        // stopping robots also stops the adapters of fleets left without an online robot
        const adapters = action === 'stop' ? stopAdaptersFor(robots) : [];
        return send(202, { job, adapters });
      }
      case 'POST /api/site': {
        const b = await body(req);
        const to = String(b.site ?? '');
        if (!SITES.includes(to)) throw httpError(400, 'unknown site');
        if (to !== site) {
          const fms = Object.keys(FMS).filter(n => findPids(FMS[n].match).length);
          if (fms.length) throw httpError(409, `stop Open-RMF first (running: ${fms.join(', ')}) - the adapters load the nav graph at start`);
          if (state.job && !state.job.endedAt) throw httpError(409, 'a robot start/stop is in progress');
          site = to;
          writeSite(site);
          broadcast();
        }
        return send(200, { site });
      }
      case 'POST /api/fms/start':
      case 'POST /api/fms/stop': {
        const b = await body(req);
        const msgs = await fmsAction(url.pathname.split('/').pop(), pickFms(b.components));
        return send(200, { messages: msgs, fms: fmsStatus() });
      }
      case 'GET /api/fms/log': {
        const name = url.searchParams.get('name') ?? '';
        if (!(name in FMS)) throw httpError(400, 'unknown component');
        return send(200, { name, lines: tail(fmsLog(name), 120).lines });
      }
      default:
        throw httpError(404, `no route ${route}`);
    }
  } catch (err) {
    send(err.status ?? 500, { error: err.message });
  }
});

server.listen(PORT, HOST, () => {
  console.log(`control server on http://${HOST}:${PORT}  robots: ${ROBOTS.join(', ')}  mode: ${mode ?? 'not chosen yet'}  launcher: ${fleetScript()}`);
  console.log(`logs: ${LOG_DIR}${ALLOW_LAN ? '  (LAN control ENABLED)' : ''}`);
  checkLaptopRouter().then(up => {
    if (up || mode === 'vda') startBridge();
  });
  if (mode === 'vda') ensureVdaBridge();
  recStart();
  // 2026-12-13: after a restart of this server the System panel knew nothing about stacks that were already running
  // ("Unknown · status not checked yet"): read them once with the launcher's read-only `status`.
  setTimeout(() => {
    try {
      if (mode && !(state.job && !state.job.endedAt)) runFleet('status', ROBOTS);
    } catch (e) {
      console.log(`[startup] status check skipped: ${e.message}`);
    }
  }, 5000);
});
