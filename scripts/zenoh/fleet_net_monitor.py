#!/usr/bin/env python3
"""fleet_net_monitor.py - is each robot staying connected, and is the link good enough for the fleet?

Launched by ~/ros2_fleet/scripts/zenoh/Monitor_Network.sh (which supplies the robot inventory + Zenoh client env).
Three layers per robot, all timestamped into one log folder:
  NET   laptop -> robot ping every 0.5 s: loss, RTT, outages (consecutive lost pings)
  WIFI  robot-side radio via SSH every 10 s: connected?, signal, bitrates, tx retries/failed,
        beacon loss, Wi-Fi disconnect count (wpa_supplicant, this boot)
  DATA  what the fleet actually depends on: gaps in /<robot>/odom as received on the laptop
        through Zenoh (a gap >= 3 s trips the robot's RMF watchdog), Zenoh router link drops
        (robot router + laptop router logs) and the watchdog's own HEARTBEAT LOST count.
Verdict per robot: RELIABLE / DEGRADED / UNRELIABLE / DOWN.
Usage:  Monitor_Network.sh [minutes]     (default: until Ctrl-C)"""
import os, sys, re, time, math, json, csv, signal, statistics, subprocess, threading, collections

ROBOTS = json.loads(os.environ['NETMON_ROBOTS'])      # [{name, ip, user, pw, ctr, ws}]
MINUTES = float(sys.argv[1]) if len(sys.argv) > 1 and float(sys.argv[1]) > 0 else 0
WS = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))   # the ros2_fleet workspace
OUT = os.path.join(WS, 'log', 'netmon_' + time.strftime('%Y%m%d_%H%M%S'))
os.makedirs(OUT, exist_ok=True)
LAPTOP_ROUTER_LOG = os.path.expanduser('~/robust_zenohd.log')
PING_IV, WIFI_IV, SHOW_IV = 0.5, 10.0, 5.0
WATCHDOG_S = 3.0
T0 = time.time()
lock = threading.Lock()
stop = threading.Event()

ev_f = open(f'{OUT}/events.csv', 'w', newline=''); ev_w = csv.writer(ev_f)
ev_w.writerow(['time', 'robot', 'layer', 'event', 'detail'])
smp_f = open(f'{OUT}/samples.csv', 'w', newline=''); smp_w = csv.writer(smp_f)
SMP_COLS = ['time', 'robot', 'verdict', 'loss_1m_pct', 'loss_all_pct', 'rtt_med_ms', 'rtt_p95_ms', 'rtt_max_ms',
            'ping_outage_max_s', 'signal_dbm', 'tx_mbit', 'rx_mbit', 'tx_failed_per_min', 'tx_retries_per_min',
            'wifi_connected', 'wifi_disconnects', 'odom_hz', 'odom_gaps_1s', 'odom_gaps_3s', 'odom_gap_max_s',
            'robot_router_closes', 'laptop_router_blocks', 'watchdog_lost']
smp_w.writerow(SMP_COLS)


def event(robot, layer, name, detail=''):
    with lock:
        ev_w.writerow([time.strftime('%H:%M:%S'), robot, layer, name, detail]); ev_f.flush()
        S[robot]['recent'].append(f"{time.strftime('%H:%M:%S')} {layer} {name} {detail}".strip())


S = {r['name']: dict(
    pings=collections.deque(), sent=0, lost=0, rtts=collections.deque(maxlen=2000), miss_run=0, outage_start=None,
    outage_max=0.0, outages=0, wifi={}, wifi_prev=None, wifi_rate={}, ssh_ok=None, zid=None,
    odom_last=None, odom_times=collections.deque(maxlen=400), odom_gap_start=None, gaps1=0, gaps3=0, gap_max=0.0,
    laptop_blocks=0, recent=collections.deque(maxlen=4)) for r in ROBOTS}


# ------------------------------------------------------------------------------------------ NET
def pinger(r):
    name, s = r['name'], S[r['name']]
    p = subprocess.Popen(['ping', '-n', '-O', '-i', str(PING_IV), '-W', '1', r['ip']],
                         stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
    ok_re = re.compile(r'icmp_seq=(\d+).*time=([\d.]+)'); miss_re = re.compile(r'no answer yet for icmp_seq=(\d+)')
    for line in p.stdout:
        if stop.is_set(): break
        now = time.time(); m = ok_re.search(line); miss = miss_re.search(line)
        if not m and not miss: continue
        with lock:
            s['sent'] += 1; s['pings'].append((now, bool(m)))
            while s['pings'] and s['pings'][0][0] < now - 60: s['pings'].popleft()
            if m:
                s['rtts'].append(float(m.group(2)))
                if s['outage_start'] is not None:
                    dur = now - s['outage_start']; s['outage_max'] = max(s['outage_max'], dur)
                    s['outage_start'] = None; back = True
                else:
                    back = False
                s['miss_run'] = 0
            else:
                s['lost'] += 1; s['miss_run'] += 1; back = False
                if s['miss_run'] == 2:                      # 2 missed in a row = ~1 s outage started
                    s['outage_start'] = now - PING_IV * 2; s['outages'] += 1
        if m and back: event(name, 'NET', 'ping_restored', f'outage {dur:.1f}s')
        if miss and s['miss_run'] == 2: event(name, 'NET', 'ping_outage_start', '')
    p.kill()


# ----------------------------------------------------------------------------------------- WIFI
REMOTE = r'''IF=$(iw dev 2>/dev/null | awk '/Interface/{print $2; exit}'); echo "if=$IF"
iw dev $IF link 2>/dev/null | awk '/Not connected/{print "connected=0"} /Connected to/{print "connected=1"} /signal:/{print "signal="$2} /tx bitrate:/{print "tx="$3} /rx bitrate:/{print "rx="$3}'
iw dev $IF station dump 2>/dev/null | awk -F: '/tx retries/{gsub(/ /,"",$2);print "retries="$2} /tx failed/{gsub(/ /,"",$2);print "failed="$2} /beacon loss/{gsub(/ /,"",$2);print "beacon_loss="$2}'
echo "disconnects=$(journalctl -b -u wpa_supplicant -u NetworkManager -o cat 2>/dev/null | grep -cE 'CTRL-EVENT-DISCONNECTED|state change: activated -> (deactivating|disconnected|failed)')"
L=__WS__/zenoh_logs
C() { __EXEC__ "$@" 2>/dev/null; }
echo "router_closes=$(C grep -c 'Closing transport' $L/router.log)"
echo "zid=$(C grep -oE 'Started Zenoh router with id [0-9a-f]+' $L/router.log | tail -1 | awk '{print $NF}')"
echo "watchdog_lost=$(C grep -ciE 'heartbeat lost' $L/watchdog.log)"'''


def wifi_poller(r):
    name, s = r['name'], S[r['name']]
    ex = f"docker exec {r['ctr']}" if r['ctr'] != 'native' else ''
    cmd = REMOTE.replace('__WS__', r['ws']).replace('__EXEC__', ex)
    env = dict(os.environ, SSHPASS=r['pw'])
    while not stop.is_set():
        t = time.time()
        try:
            out = subprocess.run(['sshpass', '-e', 'ssh', '-o', 'StrictHostKeyChecking=accept-new', '-o', 'ConnectTimeout=5',
                                  '-o', 'LogLevel=ERROR', f"{r['user']}@{r['ip']}", cmd],
                                 env=env, capture_output=True, text=True, timeout=20).stdout
            d = dict(l.split('=', 1) for l in out.splitlines() if '=' in l)
            ok = True
        except Exception:
            d, ok = {}, False
        with lock:
            was = s['ssh_ok']; s['ssh_ok'] = ok
            if ok:
                prev = s['wifi_prev']
                if prev:
                    dt = (t - prev['t']) / 60.0
                    for k in ('failed', 'retries'):
                        try: s['wifi_rate'][k] = max(0.0, (int(d.get(k, 0)) - int(prev.get(k, 0))) / dt)
                        except ValueError: pass
                    for k, lay in (('disconnects', 'WIFI'), ('router_closes', 'ZENOH'), ('watchdog_lost', 'RMF')):
                        try: delta = int(d.get(k) or 0) - int(prev.get(k) or 0)
                        except ValueError: delta = 0
                        if delta > 0: threading.Thread(target=event, args=(name, lay, f'{k}+{delta}')).start()
                    if d.get('connected') == '0' and prev.get('connected') == '1':
                        threading.Thread(target=event, args=(name, 'WIFI', 'radio_disconnected')).start()
                s['wifi'] = d; s['wifi_prev'] = dict(d, t=t)
                if d.get('zid'): s['zid'] = d['zid']
        if was is not None and was != ok: event(name, 'WIFI', 'ssh_ok' if ok else 'ssh_unreachable')
        stop.wait(max(0.0, WIFI_IV - (time.time() - t)))


# ------------------------------------------------------------------------- laptop router log
def laptop_router_tail():
    try:
        f = open(LAPTOP_ROUTER_LOG); f.seek(0, 2)
    except Exception:
        return
    zre = re.compile(r'(?:message to|peer) ([0-9a-f]{16,})')
    while not stop.is_set():
        line = f.readline()
        if not line: time.sleep(0.2); continue
        if 'Unable to push' not in line and 'Closing transport' not in line and 'Error syncing' not in line: continue
        m = zre.search(line); zid = m.group(1) if m else ''
        with lock: who = next((n for n, s in S.items() if s['zid'] and s['zid'] == zid), None)
        if who:
            with lock: S[who]['laptop_blocks'] += 1
            event(who, 'ZENOH', 'laptop_router_blocked_on_link', zid[:8])
        else:
            event('laptop', 'ZENOH', 'laptop_router_blocked', zid[:8])
        if 'EXITED' in line: event('laptop', 'ZENOH', 'laptop_router_exited')


# ------------------------------------------------------------------------------------------ DATA
def ros_layer():
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from nav_msgs.msg import Odometry
    except Exception as e:
        print('ROS layer disabled:', e); return
    rclpy.init()
    node = Node('fleet_net_monitor')
    def cb(name):
        def f(_):
            now = time.time(); s = S[name]
            with lock:
                if s['odom_gap_start'] is not None:
                    dur = now - s['odom_gap_start']; s['odom_gap_start'] = None
                    s['gap_max'] = max(s['gap_max'], dur); s['gaps1'] += 1
                    if dur >= WATCHDOG_S: s['gaps3'] += 1
                    msg = (name, 'DATA', 'odom_resumed', f'gap {dur:.1f}s' + (' (>= watchdog 3 s!)' if dur >= WATCHDOG_S else ''))
                else:
                    msg = None
                s['odom_last'] = now; s['odom_times'].append(now)
            if msg: event(*msg)
        return f
    for r in ROBOTS:
        node.create_subscription(Odometry, f"/{r['name']}/odom", cb(r['name']), qos_profile_sensor_data)
    while not stop.is_set():
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.time()
        with lock:
            for n, s in S.items():
                if s['odom_last'] is not None and s['odom_gap_start'] is None and now - s['odom_last'] > 1.0:
                    s['odom_gap_start'] = s['odom_last']
    node.destroy_node(); rclpy.shutdown()


# ------------------------------------------------------------------------------------- report
def row(n):
    s = S[n]; now = time.time(); w = s['wifi']
    p1 = list(s['pings']); l1 = 100.0 * sum(1 for _, ok in p1 if not ok) / len(p1) if p1 else float('nan')
    la = 100.0 * s['lost'] / s['sent'] if s['sent'] else float('nan')
    r = sorted(s['rtts']); med = statistics.median(r) if r else float('nan')
    p95 = r[int(0.95 * (len(r) - 1))] if r else float('nan'); mx = r[-1] if r else float('nan')
    out_now = now - s['outage_start'] if s['outage_start'] else 0.0
    outage_max = max(s['outage_max'], out_now)
    ot = [t for t in s['odom_times'] if t > now - 5]; hz = len(ot) / 5.0 if s['odom_last'] else float('nan')
    gap_now = now - s['odom_gap_start'] if s['odom_gap_start'] else 0.0
    gap_max = max(s['gap_max'], gap_now)
    def num(k):
        try: return float(w[k])
        except (KeyError, ValueError): return float('nan')
    # verdict
    if out_now >= 3 or (s['ssh_ok'] is False and (math.isnan(l1) or l1 > 50)):
        v = 'DOWN'
    elif outage_max >= WATCHDOG_S or s['gaps3'] > 0 or (not math.isnan(la) and la > 5) or s['laptop_blocks'] > 0:
        v = 'UNRELIABLE'
    elif (not math.isnan(la) and la > 1) or s['gaps1'] > 0 or (not math.isnan(p95) and p95 > 100) \
            or (not math.isnan(num('signal')) and num('signal') < -70):
        v = 'DEGRADED'
    else:
        v = 'RELIABLE'
    return dict(verdict=v, loss_1m_pct=l1, loss_all_pct=la, rtt_med_ms=med, rtt_p95_ms=p95, rtt_max_ms=mx,
                ping_outage_max_s=outage_max, signal_dbm=num('signal'), tx_mbit=num('tx'), rx_mbit=num('rx'),
                tx_failed_per_min=s['wifi_rate'].get('failed', float('nan')),
                tx_retries_per_min=s['wifi_rate'].get('retries', float('nan')),
                wifi_connected=w.get('connected', '?'), wifi_disconnects=w.get('disconnects', '?'),
                odom_hz=hz, odom_gaps_1s=s['gaps1'], odom_gaps_3s=s['gaps3'], odom_gap_max_s=gap_max,
                robot_router_closes=w.get('router_closes', '?'), laptop_router_blocks=s['laptop_blocks'],
                watchdog_lost=w.get('watchdog_lost', '?'))


COL = {'RELIABLE': '\033[32m', 'DEGRADED': '\033[33m', 'UNRELIABLE': '\033[31m', 'DOWN': '\033[41;97m'}
f1 = lambda x, d=1: '-' if isinstance(x, float) and math.isnan(x) else (f'{x:.{d}f}' if isinstance(x, float) else str(x))


def show(final=False):
    el = time.time() - T0
    lines = [f"FLEET NETWORK MONITOR  {time.strftime('%H:%M:%S')}  running {int(el//60)}m{int(el%60):02d}s   log: {OUT}",
             'robot       verdict     loss1m% lossAll%  rtt med/p95/max ms   outage  sig dBm  tx/rx Mbit  txfail/min  '
             'wifiDisc  odom Hz gaps>1s/>3s maxgap  zenoh closes rob/lap  wdLOST']
    with lock:
        rows = {n: row(n) for n in S}
        ts = time.strftime('%H:%M:%S')
        for n, d in rows.items(): smp_w.writerow([ts, n] + [f1(d[c], 2) if isinstance(d[c], float) else d[c] for c in SMP_COLS[2:]])
        smp_f.flush()
        for n, d in rows.items():
            c = COL[d['verdict']]
            lines.append(f"{n:11s} {c}{d['verdict']:10s}\033[0m  {f1(d['loss_1m_pct']):>6} {f1(d['loss_all_pct'],2):>7}  "
                         f"{f1(d['rtt_med_ms'],0):>5}/{f1(d['rtt_p95_ms'],0):>4}/{f1(d['rtt_max_ms'],0):>5}  "
                         f"{f1(d['ping_outage_max_s']):>6}s  {f1(d['signal_dbm'],0):>6}  {f1(d['tx_mbit'],0):>5}/{f1(d['rx_mbit'],0):<5} "
                         f"{f1(d['tx_failed_per_min'],0):>9}  {d['wifi_disconnects']:>8}  {f1(d['odom_hz']):>6}  "
                         f"{d['odom_gaps_1s']:>4}/{d['odom_gaps_3s']:<4} {f1(d['odom_gap_max_s']):>5}s  "
                         f"{d['robot_router_closes']:>6}/{d['laptop_router_blocks']:<6}  {d['watchdog_lost']:>6}")
        lines.append('recent events:')
        for n, s in S.items():
            for e in list(s['recent'])[-2:]: lines.append(f'  [{n}] {e}')
    txt = '\n'.join(lines)
    if final:
        plain = re.sub(r'\033\[[0-9;]*m', '', txt)
        open(f'{OUT}/summary.txt', 'w').write(plain + '\n'); print('\n' + plain)
    else:
        print('\033[2J\033[H' + txt, flush=True)


def main():
    signal.signal(signal.SIGINT, lambda *_: stop.set()); signal.signal(signal.SIGTERM, lambda *_: stop.set())
    for r in ROBOTS:
        threading.Thread(target=pinger, args=(r,), daemon=True).start()
        threading.Thread(target=wifi_poller, args=(r,), daemon=True).start()
    threading.Thread(target=laptop_router_tail, daemon=True).start()
    threading.Thread(target=ros_layer, daemon=True).start()
    end = T0 + MINUTES * 60 if MINUTES else None
    while not stop.is_set() and (end is None or time.time() < end):
        stop.wait(SHOW_IV); show()
    stop.set(); time.sleep(0.5); show(final=True)
    print(f'\nevents: {OUT}/events.csv   samples (every {SHOW_IV:.0f}s): {OUT}/samples.csv')


if __name__ == '__main__':
    main()
