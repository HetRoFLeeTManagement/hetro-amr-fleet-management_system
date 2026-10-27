#!/usr/bin/env python3
"""Measure the real VDA 5050 link to robots (no ROS, no motion): rates, loss, gaps, schema validity and the full
command round trip (laptop instantActions stateRequest -> robot side -> state that reports it FINISHED).

  ros2 run fleet_vda5050_bridge link_probe --robots limo1,hiwonder2 [--seconds 120] [--host localhost]
"""

import argparse
import json
import statistics
import threading
import time

import paho.mqtt.client as mqtt

from fleet_vda5050_bridge import config as config_mod
from fleet_vda5050_bridge.vda5050 import messages as m
from fleet_vda5050_bridge.vda5050 import protocol as p
from fleet_vda5050_bridge.vda5050 import schema


class Stats:
    def __init__(self):
        self.count = {p.STATE: 0, p.VISUALIZATION: 0, p.CONNECTION: 0}
        self.last_hid = {}
        self.lost = 0
        self.dups = 0
        self.schema_bad = 0
        self.bytes = 0
        self.last_t = {}
        self.max_gap = {p.STATE: 0.0, p.VISUALIZATION: 0.0}
        self.conn = []
        self.rtt = []
        self.pending = {}          # actionId -> send time
        self.timeouts = 0
        self.skew = []
        self.example = {}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--robots', required=True)
    ap.add_argument('--seconds', type=float, default=120.0)
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=1883)
    ap.add_argument('--config', default=None)
    args = ap.parse_args(argv)
    cfg = config_mod.load(args.config)
    robots = [cfg.robots[r] for r in args.robots.split(',')]
    st = {r.name: Stats() for r in robots}
    hdr = {r.name: p.HeaderFactory(r.manufacturer, r.serial_number) for r in robots}
    lock = threading.Lock()
    by_topic = {}
    for r in robots:
        for sub in (p.STATE, p.VISUALIZATION, p.CONNECTION):
            by_topic[r.topic(sub)] = (r.name, sub)

    def on_message(_c, _u, msg):
        now = time.monotonic()
        name, sub = by_topic.get(msg.topic, (None, None))
        if name is None:
            return
        s = st[name]
        try:
            o = json.loads(msg.payload)
        except ValueError:
            o = None
        with lock:
            s.bytes += len(msg.payload)
            if o is None or schema.errors(sub, o):
                s.schema_bad += 1
                return
            if sub == p.CONNECTION:
                s.conn.append((round(now - t0, 1), o.get('connectionState'), bool(msg.retain)))
                return
            s.count[sub] += 1
            s.example.setdefault(sub, o)
            hid = o.get('headerId')
            prev = s.last_hid.get(sub)
            if prev is not None and isinstance(hid, int):
                if hid <= prev:
                    s.dups += 1
                elif hid > prev + 1:
                    s.lost += hid - prev - 1
            s.last_hid[sub] = hid
            if sub in s.last_t:
                s.max_gap[sub] = max(s.max_gap[sub], now - s.last_t[sub])
            s.last_t[sub] = now
            try:
                s.skew.append(time.time() - p.parse_timestamp(o['timestamp']).timestamp())
            except Exception:      # noqa: BLE001
                pass
            if sub == p.STATE:
                for a in o.get('actionStates') or []:
                    t_sent = s.pending.get(a.get('actionId'))
                    if t_sent is not None and a.get('actionStatus') == 'FINISHED':
                        s.rtt.append(now - t_sent)
                        del s.pending[a['actionId']]

    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id=f'link_probe_{int(time.time())}')
    except AttributeError:
        c = mqtt.Client(client_id=f'link_probe_{int(time.time())}')
    c.on_message = on_message
    c.connect(args.host, args.port, 5)
    for t in by_topic:
        c.subscribe(t, 1)
    c.loop_start()
    t0 = time.monotonic()
    print(f'== link probe {args.robots} for {args.seconds:.0f} s (stateRequest every 1 s)', flush=True)
    next_print = t0 + 30
    while time.monotonic() - t0 < args.seconds:
        for r in robots:
            aid = m.new_id(f'{r.name}-probe')
            with lock:
                st[r.name].pending[aid] = time.monotonic()
                for k, ts in list(st[r.name].pending.items()):
                    if time.monotonic() - ts > 3.0:
                        del st[r.name].pending[k]
                        st[r.name].timeouts += 1
            c.publish(r.topic(p.INSTANT_ACTIONS), json.dumps(m.state_request(hdr[r.name], aid)), 0)
        time.sleep(1.0)
        if time.monotonic() > next_print:
            next_print += 30
            with lock:
                print('   ' + ' | '.join(f"{n}: state {s.count[p.STATE]} vis {s.count[p.VISUALIZATION]} lost {s.lost} "
                                         f"rtt n={len(s.rtt)}" for n, s in st.items()), flush=True)
    time.sleep(1.5)
    c.loop_stop()
    c.disconnect()
    dur = time.monotonic() - t0
    ok_all = True
    for n, s in st.items():
        r = sorted(s.rtt)
        q = lambda f: r[min(len(r) - 1, int(f * len(r)))] * 1e3 if r else float('nan')
        sent = len(s.rtt) + s.timeouts
        ok = (s.schema_bad == 0 and s.count[p.VISUALIZATION] / dur > 4.0 and s.count[p.STATE] / dur >= 0.9
              and s.timeouts == 0 and s.max_gap[p.VISUALIZATION] < 1.0)
        ok_all &= ok
        print(f"\n== {n}: {'RELIABLE' if ok else 'PROBLEM'}")
        print(f"   visualization {s.count[p.VISUALIZATION] / dur:.2f} Hz (max gap {s.max_gap[p.VISUALIZATION]:.2f} s) | "
              f"state {s.count[p.STATE] / dur:.2f} Hz (max gap {s.max_gap[p.STATE]:.2f} s) | {s.bytes / dur / 1024:.2f} KB/s")
        print(f"   lost messages (headerId gaps) {s.lost} | duplicates {s.dups} | schema-invalid {s.schema_bad}")
        print(f"   command round trip (stateRequest -> FINISHED in state): {len(s.rtt)}/{sent} answered, "
              f"min {q(0):.0f} / median {q(0.5):.0f} / p95 {q(0.95):.0f} / max {q(0.999):.0f} ms, timeouts {s.timeouts}")
        if s.skew:
            print(f"   robot clock vs laptop (incl. one-way delay): median {statistics.median(s.skew) * 1e3:.0f} ms")
        print(f"   connection events: {s.conn}")
    return 0 if ok_all else 1


if __name__ == '__main__':
    raise SystemExit(main())
