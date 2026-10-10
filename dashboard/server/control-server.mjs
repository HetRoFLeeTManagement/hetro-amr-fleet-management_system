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

const HOME = os.homedir();
const PORT = Number(process.env.CONTROL_PORT ?? 8787);
const HOST = process.env.CONTROL_HOST ?? '127.0.0.1';
const ALLOW_LAN = process.env.CONTROL_ALLOW_LAN === '1';
const FLEET_SCRIPT = process.env.FLEET_SCRIPT ?? path.join(HOME, 'Desktop/Fleet_Zenoh.sh');
const ROS2_FLEET = process.env.ROS2_FLEET ?? path.join(HOME, 'ros2_fleet');
const LAPTOP_ROUTER = { host: process.env.LAPTOP_ROUTER_IP ?? '192.168.0.140', port: 7447 };
const LOG_DIR = path.join(ROS2_FLEET, 'log/dashboard_control');
fs.mkdirSync(LOG_DIR, { recursive: true });

// Same environment as the `zenoh0` alias: a client of the laptop router, domain 0.
const ZENOH_ENV =
  `source /opt/ros/humble/setup.bash && source ${ROS2_FLEET}/install/setup.bash && ` +
  `export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0 PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0 && ` +
  `export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/${LAPTOP_ROUTER.host}:${LAPTOP_ROUTER.port}"]'`;

// ---------------------------------------------------------------- robots (Fleet_Zenoh.sh)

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
const STAGES = ['clock', 'router', 'bringup', 'nav', 'watchdog'];

const blankRobot = () => ({
  stages: Object.fromEntries(STAGES.map(s => [s, 'idle'])), // idle | pending | running | ok | fail | skipped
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
  const cur = STAGES.find(s => rs.stages[s] === 'running') ?? STAGES.find(s => rs.stages[s] === 'pending');
  if (cur) rs.stages[cur] = 'fail';
  for (const s of STAGES) if (rs.stages[s] === 'pending') rs.stages[s] = 'idle';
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
  // robot_zenoh.sh prints the first error lines right after "RESULT: FAIL" - keep them with the robot.
  if (inStart && rs.result === 'fail' && !/^(processes|nav|router transport|watchdog):|^not reachable/.test(msg)) {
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
  if (!starting) return;

  if (/clock offset/.test(msg)) {
    if (mark === 'FAIL') return failCurrent(r, msg);
    setStage(r, 'clock', 'ok');
    rs.detail = msg;
  } else if (/no NTP offset/.test(msg)) {
    setStage(r, 'clock', 'ok');
    rs.detail = 'clock not checked (no NTP offset)';
  } else if (/^1\/4 router/.test(msg)) {
    setStage(r, 'clock', 'ok');
    setStage(r, 'router', 'running');
    rs.detail = 'starting Zenoh router';
  } else if (/^2\/4 bringup/.test(msg)) {
    setStage(r, 'router', 'ok');
    setStage(r, 'bringup', 'running');
    rs.detail = msg.replace(/^2\/4 /, '');
  } else if (/^3\/4 navigation/.test(msg)) {
    setStage(r, 'bringup', 'ok');
    setStage(r, 'nav', 'running');
    rs.detail = 'waiting for Nav2 "Managed nodes are active"';
  } else if (/^4\/4 RMF watchdog/.test(msg)) {
    setStage(r, 'nav', 'ok');
    setStage(r, 'watchdog', 'running');
    rs.detail = 'starting RMF watchdog';
  } else if (/^4\/4 watchdog skipped/.test(msg)) {
    setStage(r, 'nav', 'ok');
    setStage(r, 'watchdog', 'skipped');
  } else if (/^RESULT: OK/.test(msg)) {
    for (const st of STAGES) if (rs.stages[st] === 'running' || rs.stages[st] === 'pending') rs.stages[st] = 'ok';
    rs.result = 'ok';
    rs.detail = 'stack up';
  } else if ((s = msg.match(/^RESULT: FAIL\s*(.*)/))) {
    // The reason names the stage (robot_zenoh.sh: "router did not start", "bringup", "navigation", "watchdog died").
    const reason = s[1] || 'failed';
    const stage = /^router/.test(reason) ? 'router' : /^bringup/.test(reason) ? 'bringup' : /^navigation/.test(reason) ? 'nav' : /^watchdog/.test(reason) ? 'watchdog' : null;
    if (stage) {
      for (const st of STAGES.slice(0, STAGES.indexOf(stage))) if (rs.stages[st] !== 'skipped') rs.stages[st] = 'ok';
      rs.stages[stage] = 'running';
    }
    failCurrent(r, `${stage ?? 'start'} failed${s[1] && !stage ? `: ${reason}` : ''}`);
  } else if (/^stop:/.test(msg)) {
    rs.detail = `old stack: ${msg.replace(/^stop: /, '')}`;
  }
}

function runFleet(action, robots) {
  if (state.job && !state.job.endedAt) throw httpError(409, `"${state.job.action}" is still running`);
  const id = ++jobSeq;
  state.job = { id, action, robots, startedAt: Date.now(), endedAt: null, exitCode: null, log: [] };
  if (action === 'start')
    for (const r of robots) {
      state.robots[r] = { ...blankRobot(), status: state.robots[r].status };
      for (const s of STAGES) state.robots[r].stages[s] = 'pending';
      state.robots[r].detail = 'queued';
    }

  // Output goes to a file (not a pipe) so a restart of this server can't SIGPIPE a half-started robot.
  const logFile = path.join(LOG_DIR, `fleet_${action}_${new Date().toISOString().replace(/[:.]/g, '-')}.log`);
  const fd = fs.openSync(logFile, 'w');
  const child = spawn(FLEET_SCRIPT, [action, '--robots', robots.join(',')], {
    cwd: path.dirname(FLEET_SCRIPT),
    stdio: ['ignore', fd, fd],
    detached: true,
  });
  fs.closeSync(fd);
  pushLog(`$ ${path.basename(FLEET_SCRIPT)} ${action} --robots ${robots.join(',')}   (log: ${logFile})`);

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

function checkLaptopRouter() {
  return new Promise(resolve => {
    const sock = net.connect({ ...LAPTOP_ROUTER, timeout: 1500 });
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
    const text = fs.readFileSync(path.join(path.dirname(FLEET_SCRIPT), 'fleet_common.sh'), 'utf8');
    const block = text.match(new RegExp(`declare -A ${name}=\\(([\\s\\S]*?)\\)\\s*$`, 'm'))?.[1] ?? '';
    return Object.fromEntries([...block.matchAll(/\[([A-Za-z0-9_]+)\]=(?:"([^"]*)"|([^\s")]+))/g)].map(m => [m[1], m[2] ?? m[3]]));
  } catch {
    return {};
  }
}
const MACS = readAssoc('MAC');
// fleet_common.sh still groups both Limos as "limo"; since 2026-10-07 each Limo has its own RMF fleet
// (~/ros2_fleet/src/limo1_fleet, limo2_fleet: limo2 has the screw jack for deliveries).
const FLEET_OF = { ...readAssoc('FLEETOF'), limo1: 'limo1', limo2: 'limo2' };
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

/** Peer IPs with an established TCP link to the laptop Zenoh router (= robot routers that are linked). */
async function zenohPeers() {
  const out = await run('ss', ['-Htn', 'state', 'established', '( sport = :7447 )']);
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

// srcDir: package folder under ~/ros2_fleet/src. The Limo adapters use the shared nav graph of limo_rmf_fleet.
const adapter = (fleet, pkg, srcDir = `${fleet}_rmf_fleet`, graphDir = srcDir) => ({
  label: `${fleet} adapter`,
  kind: 'adapter',
  cmd:
    `cd ${ROS2_FLEET} && exec ros2 run ${pkg} fleet_adapter ` +
    `-c ${ROS2_FLEET}/src/${srcDir}/config/${fleet}_fleet_config.yaml ` +
    `-n ${ROS2_FLEET}/src/${graphDir}/nav_graph/0.yaml`,
  match: new RegExp(`/${fleet}_fleet_config\\.yaml`),
});

// Start order matters: schedule → dispatcher → adapters (FMS_STARTUP_FOR_DASHBOARD.md §4).
const FMS = {
  schedule: { label: 'Traffic schedule', kind: 'core', cmd: 'exec ros2 run rmf_traffic_ros2 rmf_traffic_schedule', match: /rmf_traffic_schedule/ },
  dispatcher: { label: 'Task dispatcher', kind: 'core', cmd: 'exec ros2 run rmf_task_ros2 rmf_task_dispatcher', match: /rmf_task_dispatcher/ },
  // The old combined limo_fleet_adapter must NOT run next to these two (it would register both Limos again).
  limo1: adapter('limo1', 'limo1_fleet_adapter', 'limo1_fleet', 'limo_rmf_fleet'),
  limo2: adapter('limo2', 'limo2_fleet_adapter', 'limo2_fleet', 'limo_rmf_fleet'),
  hiwonder: adapter('hiwonder', 'hiwonder_fleet_adapter'),
  turtlebot: adapter('turtlebot', 'turtlebot_fleet_adapter'),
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
  const child = spawn('bash', ['-c', `${ZENOH_ENV} && ${c.cmd}`], { stdio: ['ignore', fd, fd], detached: true, cwd: HOME });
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
 * Robots being stopped → the fleet adapters of fleets with no other robot still online (hiwonder: only when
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
      const order = Object.keys(FMS).filter(n => names.includes(n));
      const wantsAdapter = order.some(n => FMS[n].kind === 'adapter');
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
  const child = spawn('bash', ['-c', `${ZENOH_ENV} && exec python3 -u ${BRIDGE_PY}`], { stdio: ['pipe', 'pipe', 'pipe'] });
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
    if (bridge === child) setTimeout(startBridge, 3000); // keep it alive
    console.error(`[bridge] exited (${code}), restarting in 3 s`);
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

function sendEvent(name, payload) {
  if (!clients.size) return;
  const data = `event: ${name}\ndata: ${JSON.stringify(payload)}\n\n`;
  for (const res of clients) res.write(data);
}

// ---------------------------------------------------------------- WMS demo tasks (wms_v2.py)

const WMS_SCRIPT = process.env.WMS_SCRIPT ?? path.join(ROS2_FLEET, 'wms_v2.py');
const PLACE_RE = /^[A-Za-z0-9_]+$/;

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
      return { prefix, kind: 'delivery', places, payload: { sku, quantity }, handler };
    }
    return { prefix, places };
  });
}

// ---------------------------------------------------------------- developer terminals (live logs)
// Every process of the system as a live terminal: laptop processes from their log files, robot stack logs
// (robot_zenoh.sh writes <workspace>/zenoh_logs/{router,hw,nav,watchdog}.log) over SSH with tail -F.

const ROBOT_LOGS = { router: 'Zenoh router', hw: 'Bringup (drivers)', nav: 'Navigation (Nav2)', watchdog: 'RMF watchdog' };
const USER_OF = readAssoc('USER');
const CTR_OF = readAssoc('CTR');
const WS_OF = readAssoc('WS');
const FLEET_COMMON = path.join(path.dirname(FLEET_SCRIPT), 'fleet_common.sh');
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
    { id: 'laptop:launcher', label: 'Fleet launcher (Fleet_Zenoh.sh)', file: latestJobLog() },
    { id: 'laptop:zenohd', label: 'Laptop Zenoh router', file: path.join(HOME, 'robust_zenohd.log') },
    ...Object.entries(FMS).map(([n, c]) => ({ id: `laptop:${n}`, label: c.kind === 'core' ? c.label : `${c.label} (RMF)`, file: fmsLog(n) })),
    { id: 'laptop:bridge', label: 'Dashboard fleet bridge', file: BRIDGE_LOG },
  ].map(x => ({ ...x, group: 'Laptop', available: !!x.file && fs.existsSync(x.file) }));
  const robots = ROBOTS.flatMap(r =>
    Object.entries(ROBOT_LOGS).map(([k, label]) => ({ id: `robot:${r}:${k}`, label, group: r, available: !!(WS_OF[r] && USER_OF[r]) })),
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
    const file = name === 'launcher' ? latestJobLog() : name === 'zenohd' ? path.join(HOME, 'robust_zenohd.log') : name === 'bridge' ? BRIDGE_LOG : name in FMS ? fmsLog(name) : null;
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

  const m = source.match(/^robot:([A-Za-z0-9_]+):(router|hw|nav|watchdog)$/);
  if (!m || !ROBOTS.includes(m[1])) return send('status', { state: 'error', message: 'unknown source' });
  const [, robot, log] = m;
  if (!WS_OF[robot] || !USER_OF[robot]) return send('status', { state: 'error', message: `${robot} is not in fleet_common.sh` });
  send('status', { state: 'connecting', message: `finding ${robot} on the Fleet Wi-Fi…` });
  reach()
    .then(rep => {
      const ip = rep.robots[robot]?.ip;
      if (!ip) return send('status', { state: 'error', message: `${robot} is not on the Fleet Wi-Fi (powered off?)` });
      const file = `${WS_OF[robot]}/zenoh_logs/${log}.log`;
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
      const files = Object.keys(ROBOT_LOGS).map(k => `${WS_OF[r]}/zenoh_logs/${k}.log`).join(' ');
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
          const m = line.match(/^==> .*\/zenoh_logs\/(\w+)\.log <==$/); // tail -v header: which file follows
          if (m) cur = m[1];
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
const snapshot = () => ({ robots: state.robots, stages: STAGES, job: state.job, laptopRouter: state.laptopRouter, fms: fmsStatus(), fmsBusy, at: Date.now() });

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
setInterval(() => checkLaptopRouter().then(broadcast), 5000);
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

    switch (route) {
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
        if (!['jog_up', 'jog_down', 'jog_stop', 'up', 'down', 'mark_down', 'mark_up'].includes(action)) throw httpError(400, 'bad jack action');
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
        const job = runFleet(action, robots);
        // stopping robots also stops the adapters of fleets left without an online robot
        const adapters = action === 'stop' ? stopAdaptersFor(robots) : [];
        return send(202, { job, adapters });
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
  console.log(`control server on http://${HOST}:${PORT}  robots: ${ROBOTS.join(', ')}  launcher: ${FLEET_SCRIPT}`);
  console.log(`logs: ${LOG_DIR}${ALLOW_LAN ? '  (LAN control ENABLED)' : ''}`);
  checkLaptopRouter();
  startBridge();
  recStart();
});
