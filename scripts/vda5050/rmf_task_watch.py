#!/usr/bin/env python3
"""rmf_task_watch.py - follow every RMF task from dispatch to the end (laptop, read-only).

  /dispatch_states : which fleet / robot each task was given to (or FAILED_TO_ASSIGN)
  /fleet_states    : which task each robot is doing now -> started / ended, time taken, robot pose
Prints one line per event + a summary every --summary s; exits when every seen task has ended and the robots are idle
for 20 s (or --timeout).   source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh;  python3 rmf_task_watch.py [--log FILE] [--timeout 3600]
"""
import argparse, math, time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rmf_task_msgs.msg import DispatchStates
from rmf_fleet_msgs.msg import FleetState

ST = {0: 'UNINIT', 1: 'QUEUED', 2: 'SELECTED', 3: 'DISPATCHED', 4: 'FAILED_TO_ASSIGN', 5: 'CANCELED_IN_FLIGHT'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--log', default='')
    ap.add_argument('--timeout', type=float, default=3600)
    ap.add_argument('--summary', type=float, default=60)
    a = ap.parse_args()
    log = open(a.log, 'a', buffering=1) if a.log else None
    t0 = time.time()

    def out(s):
        line = f'{time.strftime("%H:%M:%S")} +{time.time() - t0:6.0f}s {s}'
        print(line, flush=True)
        if log:
            log.write(line + '\n')

    rclpy.init()
    n = rclpy.create_node('rmf_task_watch')
    tasks = {}            # id -> dict(assign, status, robot, start, end)
    robots = {}           # robot -> (task_id, x, y, t)

    def on_dispatch(m):
        for d in list(m.active) + list(m.finished):
            t = tasks.setdefault(d.task_id, {'status': None, 'assign': '', 'start': None, 'end': None, 'robot': ''})
            st = ST.get(d.status, str(d.status))
            asg = f'{d.assignment.fleet_name}/{d.assignment.expected_robot_name}' if d.assignment.is_assigned else ''
            if st != t['status'] or asg != t['assign']:
                t['status'], t['assign'] = st, asg
                out(f'DISPATCH {d.task_id}: {st} {asg} {" ".join(d.errors)[:150]}')

    def on_fleet(m):
        now = time.time()
        for r in m.robots:
            prev = robots.get(r.name, ('', 0, 0, now))[0]
            robots[r.name] = (r.task_id, r.location.x, r.location.y, now)
            if r.task_id == prev:
                continue
            if prev and prev in tasks and tasks[prev]['end'] is None:
                t = tasks[prev]
                t['end'] = now
                out(f'END   {prev} on {r.name} after {now - (t["start"] or now):.0f} s at ({r.location.x:.2f},{r.location.y:.2f})')
            if r.task_id:
                t = tasks.setdefault(r.task_id, {'status': None, 'assign': '', 'start': None, 'end': None, 'robot': ''})
                if t['start'] is None:
                    t['start'], t['robot'] = now, r.name
                    out(f'START {r.task_id} on {r.name} at ({r.location.x:.2f},{r.location.y:.2f}) batt {r.battery_percent:.0f}%')

    n.create_subscription(DispatchStates, '/dispatch_states', on_dispatch,
                          QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))
    n.create_subscription(FleetState, '/fleet_states', on_fleet, 10)
    last_sum, idle_since = time.time(), None
    while time.time() - t0 < a.timeout:
        rclpy.spin_once(n, timeout_sec=0.2)
        if time.time() - last_sum >= a.summary:
            last_sum = time.time()
            done = sum(1 for t in tasks.values() if t['end'])
            fail = sum(1 for t in tasks.values() if t['status'] == 'FAILED_TO_ASSIGN')
            busy = {r: v[0] for r, v in robots.items() if v[0]}
            out(f'SUMMARY tasks seen {len(tasks)}, ended {done}, failed-to-assign {fail}, running {busy}')
        user = [k for k in tasks if not k.startswith('charge') and 'charge' not in k]
        idle = robots and not any(v[0] for v in robots.values())
        # a task can start and end between two /fleet_states samples (e.g. the robot is already at the place):
        # dispatched, never seen on a robot, and every robot idle = done
        # tasks from earlier runs are listed too: only finish once this session saw a task start (or after --timeout)
        all_done = tasks and idle and any(t['start'] for t in tasks.values()) and all(tasks[k]['end'] or tasks[k]['status'] in ('FAILED_TO_ASSIGN', 'DISPATCHED')
                                          for k in user)
        idle_since = (idle_since or time.time()) if all_done else None
        if idle_since and time.time() - idle_since > 20:
            break
    out('FINAL ' + ', '.join(f'{k}:{t["robot"] or t["assign"]}:'
                             f'{"%.0fs" % (t["end"] - t["start"]) if t["end"] and t["start"] else ("instant" if t["status"] == "DISPATCHED" else t["status"])}'
                             for k, t in sorted(tasks.items())))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
