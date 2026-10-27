#!/usr/bin/env python3
"""rmf_chain_monitor.py [minutes] [out_dir] - end-to-end latency of the RMF -> Nav2 -> robot chain.

Per robot, per leg, it timestamps:
  T0 RMF clearance       fleet adapter log "[r] Clearance granted -> ..."   (laptop clock)
  T1 Nav2 goal accepted  /r/navigate_to_pose/_action/status  goal_info.stamp (robot clock, NTP-synced)
  T2 first cmd_vel       first non-zero /r/cmd_vel after T1                   (laptop receive time)
  T3 wheels moving       /r/odom speed > 2 cm/s                               (laptop receive time)
  T4 Nav2 finished       status SUCCEEDED / ABORTED / CANCELED                (laptop receive time)
  T5 leg finished (RMF)  adapter log "[r] Leg finished."                      (laptop clock)
  T6 next clearance      next "Clearance granted" for that robot
Also: AMCL publish interval + delivery age, adapter "AMCL cov ... withheld" warnings, Nav2 aborts,
traffic "Stopping" overrides. Writes events.csv + legs.csv and prints a summary every minute.
Run with the laptop's Zenoh client env (zenoh0)."""
import sys, os, glob, re, time, math, csv, threading, statistics, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from action_msgs.msg import GoalStatusArray, GoalStatus
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

ROBOTS = ['limo1', 'limo2', 'hiwonder1', 'hiwonder2']
MIN = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.expanduser('~/ros2_fleet/log/rmf_chain_' + time.strftime('%Y%m%d_%H%M%S'))
os.makedirs(OUT, exist_ok=True)
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED', GoalStatus.STATUS_CANCELED: 'CANCELED'}
LOG_RE = re.compile(r'\[(?:INFO|WARN|ERROR)\] \[(\d+\.\d+)\] \[[^\]]+\]: \[(\w+)\] (.*)')


class Leg:
    def __init__(self, r): self.r = r; self.t = {}; self.result = ''; self.goal = ''


class Mon(Node):
    def __init__(self):
        super().__init__('rmf_chain_monitor')
        self.lock = threading.Lock()
        self.ev = open(f'{OUT}/events.csv', 'w', newline=''); self.evw = csv.writer(self.ev)
        self.evw.writerow(['wall_time', 'robot', 'event', 'detail'])
        self.legs = {r: [] for r in ROBOTS}          # completed + current legs
        self.cur = {r: None for r in ROBOTS}
        self.seen_goals = {r: {} for r in ROBOTS}    # goal uuid -> last status
        self.moving = {r: False for r in ROBOTS}
        self.amcl_last = {r: None for r in ROBOTS}; self.amcl_dt = {r: [] for r in ROBOTS}; self.amcl_age = {r: [] for r in ROBOTS}
        self.counts = {r: {'cov_withheld': 0, 'stop_override': 0, 'nav2_not_done': 0} for r in ROBOTS}
        st_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for r in ROBOTS:
            self.create_subscription(GoalStatusArray, f'/{r}/navigate_to_pose/_action/status', lambda m, r=r: self.on_status(r, m), st_qos)
            self.create_subscription(Twist, f'/{r}/cmd_vel', lambda m, r=r: self.on_cmd(r, m), 10)
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.on_odom(r, m), qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped, f'/{r}/amcl_pose', lambda m, r=r: self.on_amcl(r, m), 10)
        self.logs = {}                                # path -> file offset
        threading.Thread(target=self.tail_logs, daemon=True).start()

    # ------------------------------------------------------------------ helpers
    def event(self, r, name, detail='', t=None):
        t = t or time.time()
        self.evw.writerow([f'{t:.3f}', r, name, detail]); self.ev.flush()
        return t

    def new_leg(self, r, t0, detail):
        with self.lock:
            prev = self.cur[r]
            if prev is not None and 'T6' not in prev.t: prev.t['T6'] = t0
            leg = Leg(r); leg.t['T0'] = t0; leg.goal = detail
            self.legs[r].append(leg); self.cur[r] = leg

    # ------------------------------------------------------------------ adapter logs (T0, T5)
    def tail_logs(self):
        while rclpy.ok():
            for p in glob.glob(os.path.expanduser('~/.ros/log/python3_*.log')):
                if p not in self.logs:
                    # only files of RUNNING adapters; start at END so history isn't replayed
                    try:
                        pid = int(os.path.basename(p).split('_')[1])
                        cmd = open(f'/proc/{pid}/cmdline').read()
                    except Exception:
                        continue
                    if 'fleet_adapter' not in cmd: continue
                    self.logs[p] = os.path.getsize(p)
                    self.event('-', 'watching_adapter_log', os.path.basename(p))
                try:
                    with open(p) as f:
                        f.seek(self.logs[p]); data = f.read(); self.logs[p] = f.tell()
                except Exception:
                    continue
                for line in data.splitlines():
                    m = LOG_RE.search(line)
                    if not m or m.group(2) not in ROBOTS: continue
                    t, r, msg = float(m.group(1)), m.group(2), m.group(3)
                    if msg.startswith('Clearance granted'):
                        self.event(r, 'T0_rmf_clearance', msg[len('Clearance granted -> '):], t); self.new_leg(r, t, msg)
                    elif msg.startswith('Leg finished'):
                        self.event(r, 'T5_leg_finished', '', t)
                        with self.lock:
                            if self.cur[r] is not None and 'T5' not in self.cur[r].t: self.cur[r].t['T5'] = t
                    elif 'state withheld' in msg:
                        self.counts[r]['cov_withheld'] += 1; self.event(r, 'amcl_cov_withheld', msg[:60], t)
                    elif 'Traffic override' in msg:
                        self.counts[r]['stop_override'] += 1; self.event(r, 'rmf_stop_override', '', t)
                    elif 're-sending the same goal' in msg:
                        self.event(r, 'adapter_abort_retry', msg[:70], t)
                    elif 'not marking complete' in msg:
                        self.counts[r]['nav2_not_done'] += 1; self.event(r, 'nav2_goal_not_succeeded', msg[:60], t)
            time.sleep(0.1)

    # ------------------------------------------------------------------ Nav2 action status (T1, T4)
    def on_status(self, r, m):
        now = time.time()
        for s in m.status_list:
            gid = bytes(s.goal_info.goal_id.uuid).hex()[:8]
            last = self.seen_goals[r].get(gid)
            if last == s.status: continue
            self.seen_goals[r][gid] = s.status
            if last is None and s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
                acc = s.goal_info.stamp.sec + s.goal_info.stamp.nanosec * 1e-9
                self.event(r, 'T1_nav2_accepted', gid, acc)
                with self.lock:
                    leg = self.cur[r]
                    if leg is None or 'T1' in leg.t:             # goal not from RMF (RViz / tool)
                        leg = Leg(r); leg.goal = 'non-RMF goal'; self.legs[r].append(leg); self.cur[r] = leg
                    leg.t['T1'] = acc; leg.gid = gid
            elif s.status in STATUS:
                self.event(r, 'T4_nav2_' + STATUS[s.status], gid, now)
                with self.lock:
                    leg = self.cur[r]
                    if leg is not None and getattr(leg, 'gid', None) == gid and 'T4' not in leg.t:
                        leg.t['T4'] = now; leg.result = STATUS[s.status]

    # ------------------------------------------------------------------ controller + wheels (T2, T3)
    def on_cmd(self, r, m):
        if abs(m.linear.x) + abs(m.linear.y) + abs(m.angular.z) < 1e-3: return
        with self.lock:
            leg = self.cur[r]
            if leg is not None and 'T1' in leg.t and 'T2' not in leg.t:
                leg.t['T2'] = time.time(); self.event(r, 'T2_first_cmd_vel', f'{m.linear.x:.2f},{m.linear.y:.2f},{m.angular.z:.2f}', leg.t['T2'])

    def on_odom(self, r, m):
        v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        mv = v > 0.02 or abs(m.twist.twist.angular.z) > 0.05
        if mv and not self.moving[r]:
            with self.lock:
                leg = self.cur[r]
                if leg is not None and 'T2' in leg.t and 'T3' not in leg.t:
                    leg.t['T3'] = time.time(); self.event(r, 'T3_wheels_moving', f'{v:.2f}', leg.t['T3'])
        self.moving[r] = mv

    def on_amcl(self, r, m):
        now = time.time(); st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.amcl_last[r] is not None and self.moving[r]: self.amcl_dt[r].append(now - self.amcl_last[r])
        self.amcl_last[r] = now; self.amcl_age[r].append(now - st)

    # ------------------------------------------------------------------ report
    def summary(self, final=False):
        def stat(v):
            v = [x for x in v if x is not None and -5 < x < 600]
            if not v: return '      -'
            return f'{statistics.median(v)*1e3:6.0f} / {max(v)*1e3:6.0f}'
        lines = [f'==== {time.strftime("%H:%M:%S")}  (median / max, ms)']
        hdr = ['robot', 'legs', 'RMF->Nav2 accept', 'accept->cmd_vel', 'cmd_vel->wheels', 'Nav2 done->RMF leg done', 'RMF turnaround', 'AMCL interval', 'AMCL age', 'fails', 'cov', 'stops']
        lines.append(' | '.join(hdr))
        rows = []
        with self.lock:
            for r in ROBOTS:
                L = self.legs[r]
                d = lambda a, b: [l.t[b] - l.t[a] for l in L if a in l.t and b in l.t]
                fails = sum(1 for l in L if l.result in ('ABORTED', 'CANCELED'))
                rows.append([r, str(len(L)), stat(d('T0', 'T1')), stat(d('T1', 'T2')), stat(d('T2', 'T3')), stat(d('T4', 'T5')),
                             stat(d('T5', 'T6')), stat(self.amcl_dt[r]), stat(self.amcl_age[r]), str(fails),
                             str(self.counts[r]['cov_withheld']), str(self.counts[r]['stop_override'])])
        for row in rows: lines.append(' | '.join(row))
        txt = '\n'.join(lines); print(txt, flush=True)
        if final:
            with open(f'{OUT}/legs.csv', 'w', newline='') as f:
                w = csv.writer(f); w.writerow(['robot', 'goal', 'result'] + [f'T{i}' for i in range(7)])
                for r in ROBOTS:
                    for l in self.legs[r]: w.writerow([r, l.goal, l.result] + [f'{l.t[k]:.3f}' if k in l.t else '' for k in [f'T{i}' for i in range(7)]])
            open(f'{OUT}/summary.txt', 'w').write(txt + '\n')


rclpy.init(); n = Mon(); end = time.time() + MIN * 60; nxt = time.time() + 60
print(f'rmf_chain_monitor: {MIN:.0f} min, output {OUT}', flush=True)
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() > nxt: n.summary(); nxt += 60
n.summary(final=True)
