#!/usr/bin/env python3
"""leg_quality.py NS ADAPTER_LOG MAX_SECONDS [OUT.csv] - how cleanly does a robot drive RMF legs?

Records TF map->NS_base_footprint (20 Hz), /NS/cmd_vel and AMCL map->odom corrections, and splits
the run into legs using the fleet adapter's "[NS] Clearance granted -> [x y yaw]" lines.
Stops when the adapter logs "Beginning a new charging task" (patrol done) or after MAX_SECONDS.
Per leg and in total it reports:
  dev   - max / mean sideways deviation from the straight lane start->target (cm)
  eff   - straight distance / distance actually driven (1.00 = perfectly straight)
  wob   - heading wobble: total |turn| beyond the net turn, in degrees per metre driven
  flips - steering reversals: sign changes of commanded wz (|wz| > 0.15) per metre
  v     - mean speed while moving (m/s)
  amcl  - map->odom correction jumps (median / max cm)
"""
import sys, re, time, math, statistics, csv, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

NS, LOG, MAXS = sys.argv[1], sys.argv[2], float(sys.argv[3])
OUT = sys.argv[4] if len(sys.argv) > 4 else None
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

rclpy.init(); n = Node('leg_quality'); buf = Buffer(); TransformListener(buf, n)
poses, cmds, jumps = [], [], []; last_m2o = [None]
n.create_subscription(Twist, f'/{NS}/cmd_vel', lambda m: cmds.append((time.time(), m.linear.x, m.angular.z)), 10)
def tf_cb(m):
    for t in m.transforms:
        if t.header.frame_id == 'map' and t.child_frame_id == f'{NS}_odom':
            p = (t.transform.translation.x, t.transform.translation.y)
            if last_m2o[0] and math.hypot(p[0] - last_m2o[0][0], p[1] - last_m2o[0][1]) > 1e-4:
                jumps.append(math.hypot(p[0] - last_m2o[0][0], p[1] - last_m2o[0][1]) * 100)
            last_m2o[0] = p
n.create_subscription(TFMessage, '/tf', tf_cb, 100)
def sample():
    try:
        tr = buf.lookup_transform('map', f'{NS}_base_footprint', rclpy.time.Time()).transform
        poses.append((time.time(), tr.translation.x, tr.translation.y, yaw(tr.rotation)))
    except Exception:
        pass
n.create_timer(0.05, sample)

f = open(LOG); f.seek(0, 2); legs = []; t0 = time.time()
cre = re.compile(r'\[' + NS + r'\] Clearance granted -> \[\s*([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)')
done = False
while time.time() - t0 < MAXS and not done:
    rclpy.spin_once(n, timeout_sec=0.02)
    for line in iter(f.readline, ''):
        m = cre.search(line)
        if m: legs.append((time.time(), float(m.group(1)), float(m.group(2))))
        if legs and 'Beginning a new charging task' in line: done = True
legs.append((time.time(), None, None))

rows = []
def stats(t_a, t_b, tx, ty):
    P = [p for p in poses if t_a <= p[0] <= t_b]
    if len(P) < 5: return None
    sx, sy = P[0][1], P[0][2]; L = math.hypot(tx - sx, ty - sy)
    drv = sum(math.hypot(P[i][1] - P[i-1][1], P[i][2] - P[i-1][2]) for i in range(1, len(P)))
    if L > 0.05:
        ux, uy = (tx - sx) / L, (ty - sy) / L
        dev = [abs((p[1] - sx) * uy - (p[2] - sy) * ux) * 100 for p in P]
    else:
        dev = [0.0]
    turns = [wrap(P[i][3] - P[i-1][3]) for i in range(1, len(P))]
    wob = (sum(abs(t) for t in turns) - abs(sum(turns))) * 180 / math.pi
    C = [c for c in cmds if t_a <= c[0] <= t_b and abs(c[2]) > 0.15]
    flips = sum(1 for i in range(1, len(C)) if (C[i][2] > 0) != (C[i-1][2] > 0))
    mv = [c[1] for c in cmds if t_a <= c[0] <= t_b and abs(c[1]) > 0.02]
    return dict(len=L, drv=drv, dev_max=max(dev), dev_mean=statistics.mean(dev), eff=min(1.0, L / drv) if drv > 0.05 else 1.0,
                wob=wob / max(drv, 0.3), flips=flips / max(drv, 0.3), v=statistics.mean(mv) if mv else 0.0, dur=t_b - t_a, wob_abs=wob, flips_abs=flips)
print(f'{NS}: {len(legs)-1} legs recorded in {time.time()-t0:.0f} s')
print(' leg  len_m  time_s  dev_max/mean_cm  eff   wobble_deg/m  flips/m  v_m/s')
for i in range(len(legs) - 1):
    s = stats(legs[i][0], legs[i+1][0], legs[i][1], legs[i][2])
    if not s: continue
    rows.append(s)
    print(f' {i+1:3d}  {s["len"]:5.2f}  {s["dur"]:6.1f}  {s["dev_max"]:6.1f}/{s["dev_mean"]:4.1f}      {s["eff"]:.2f}  {s["wob"]:8.1f}     {s["flips"]:5.1f}   {s["v"]:.2f}')
if rows:
    D = sum(r['drv'] for r in rows); T = sum(r['dur'] for r in rows)
    print(f'TOTAL driven {D:.1f} m in {T:.0f} s | mean dev {statistics.mean(r["dev_mean"] for r in rows):.1f} cm, worst {max(r["dev_max"] for r in rows):.1f} cm | '
          f'eff {sum(r["len"] for r in rows)/D:.2f} | wobble {sum(r["wob_abs"] for r in rows)/D:.1f} deg/m | flips {sum(r["flips_abs"] for r in rows)/D:.2f}/m | '
          f'avg speed {D/T:.2f} m/s')
if jumps: print(f'AMCL corrections: {len(jumps)}, median {statistics.median(jumps):.1f} cm, max {max(jumps):.1f} cm')
if OUT:
    with open(OUT, 'w', newline='') as fo:
        w = csv.writer(fo); w.writerow(['t', 'x', 'y', 'yaw']); w.writerows(poses)
