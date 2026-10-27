#!/usr/bin/env python3
"""Watch what really goes over MQTT and check every VDA 5050 message against the official
2.0.0 JSON schema. No ROS needed.

  ros2 run fleet_vda5050_bridge mqtt_monitor [--host localhost] [--topics 'uagv/#,fms/#']
                                             [--hide visualization,state] [--jsonl out.jsonl]
                                             [--seconds N]

One line per message:  time  topic  bytes  summary  [SCHEMA OK | SCHEMA ERROR ...]
Exit code 1 if any VDA 5050 message violated the schema.
"""

import argparse
import json
import signal
import threading
import time

import paho.mqtt.client as mqtt

from fleet_vda5050_bridge.vda5050 import protocol as p
from fleet_vda5050_bridge.vda5050 import schema


def summary(sub, o):
    if not isinstance(o, dict):
        return '(not JSON)'
    if sub == p.ORDER:
        acts = [a['actionType'] for n in o.get('nodes', []) for a in n.get('actions', [])]
        g = (o.get('nodes') or [{}])[-1].get('nodePosition', {})
        return (f"order {o.get('orderId')} upd {o.get('orderUpdateId')} nodes {len(o.get('nodes', []))} "
                f"goal ({g.get('x', 0):.2f},{g.get('y', 0):.2f}){' actions ' + ','.join(acts) if acts else ''}")
    if sub == p.INSTANT_ACTIONS:
        return 'actions ' + ', '.join(
            a.get('actionType', '?') + ('(' + ','.join(f"{kv['key']}={kv['value']}" for kv in a.get('actionParameters', [])) + ')'
                                        if a.get('actionParameters') else '') for a in o.get('actions', []))
    if sub == p.STATE:
        acts = ','.join(f"{a['actionType']}:{a['actionStatus']}" for a in o.get('actionStates', [])[-3:])
        errs = ','.join(f"{e['errorType']}/{e['errorLevel']}" for e in o.get('errors', []))
        return (f"order {o.get('orderId') or '-'} last {o.get('lastNodeId') or '-'} nodes {len(o.get('nodeStates', []))} "
                f"driving {o.get('driving')} loads {len(o.get('loads', []) or [])}"
                f"{' actions ' + acts if acts else ''}{' ERRORS ' + errs if errs else ''}")
    if sub == p.VISUALIZATION:
        ap = o.get('agvPosition', {})
        return f"pose ({ap.get('x', 0):.2f},{ap.get('y', 0):.2f},{ap.get('theta', 0):.2f})"
    if sub == p.CONNECTION:
        return o.get('connectionState', '?')
    return json.dumps(o)[:120]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=1883)
    ap.add_argument('--topics', default='uagv/#,fms/#')
    ap.add_argument('--hide', default='', help='subtopics not printed (still validated/logged)')
    ap.add_argument('--jsonl', default='', help='append every message as one JSON line to this file')
    ap.add_argument('--seconds', type=float, default=0, help='stop after N s (0 = until Ctrl+C)')
    args = ap.parse_args(argv)

    hide = {h for h in args.hide.split(',') if h}
    out = open(args.jsonl, 'a') if args.jsonl else None
    stats = {'messages': 0, 'schema_errors': 0, 'bytes': 0}
    lock = threading.Lock()
    t0 = time.monotonic()

    def on_message(_c, _u, msg):
        try:
            obj = json.loads(msg.payload.decode())
        except Exception:      # noqa: BLE001
            obj = None
        parts = msg.topic.split('/')
        sub = parts[4] if len(parts) == 5 and parts[0] == 'uagv' else None
        errs = []
        if sub in p.SUBTOPICS:
            errs = ['payload is not JSON'] if obj is None else schema.errors(sub, obj)
        with lock:
            stats['messages'] += 1
            stats['bytes'] += len(msg.payload)
            stats['schema_errors'] += bool(errs)
            if out:
                out.write(json.dumps({'t': round(time.monotonic() - t0, 3), 'topic': msg.topic, 'qos': msg.qos,
                                      'retain': bool(msg.retain), 'bytes': len(msg.payload), 'payload': obj,
                                      'schema_errors': errs}) + '\n')
                out.flush()
        if sub not in hide or errs:
            check = '' if sub is None else ('  [SCHEMA OK]' if not errs else '  [SCHEMA ERROR] ' + ' | '.join(errs[:3]))
            print(f"{time.strftime('%H:%M:%S')} {msg.topic:<45} {len(msg.payload):5d} B  "
                  f"{summary(sub, obj) if sub else json.dumps(obj)[:100]}{check}", flush=True)

    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id=f'mqtt_monitor_{int(time.time())}')
    except AttributeError:
        client = mqtt.Client(client_id=f'mqtt_monitor_{int(time.time())}')
    client.on_message = on_message
    client.on_connect = lambda c, _u, _f, rc: [c.subscribe(t, 1) for t in args.topics.split(',') if t]
    client.connect(args.host, args.port, keepalive=10)
    client.loop_start()
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    stop.wait(args.seconds or None)
    client.loop_stop()
    client.disconnect()
    if out:
        out.close()
    print(f"-- {stats['messages']} messages, {stats['bytes']} bytes, {stats['schema_errors']} with schema errors")
    return 1 if stats['schema_errors'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
