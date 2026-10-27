#!/usr/bin/env python3
"""wifi_watch.py - is the Fleet Wi-Fi / router coping?  (laptop only, read-only, nothing is configured)

Every --period seconds one line per host + one summary line:
  * ping (5 Hz) laptop -> internet (8.8.8.8, = router uplink up?), -> router and -> each robot: loss %, round trips
  * laptop Wi-Fi (iw station dump): signal, tx retries / failed since the last line, bitrate
  * MQTT through the broker ($SYS load, 1-min average, reported by Mosquitto per minute): KB/s in and out
  * each robot's own Wi-Fi (SSH /proc/net/wireless, every 30 s): signal level dBm, link quality
The router itself (D-Link, https://192.168.0.1) needs a login - not used; everything is measured from outside.

  python3 wifi_watch.py [--robots limo1,hiwonder1,hiwonder2,turtlebot1] [--period 10] [--log FILE]
Ctrl+C to stop. Rough guide: router loss > 1 % or p95 > 50 ms while the robots are quiet = the Wi-Fi is struggling.
"""

import argparse
import os
import re
import statistics
import subprocess
import threading
import time

IPS = {'internet': '8.8.8.8', 'router': '192.168.0.1', 'limo1': '192.168.0.179', 'limo2': '192.168.0.141', 'hiwonder1': '192.168.0.106',
       'hiwonder2': '192.168.0.197', 'turtlebot1': '192.168.0.246'}
COMMON = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'fleet_common.sh')


class Pinger(threading.Thread):
    """ping -i 0.2 forever; keeps (time, rtt or None) samples."""

    def __init__(self, ip):
        super().__init__(daemon=True)
        self.ip, self.samples, self.lock = ip, [], threading.Lock()

    def run(self):
        p = subprocess.Popen(['ping', '-n', '-O', '-i', '0.2', '-W', '1', self.ip], stdout=subprocess.PIPE,
                             stderr=subprocess.DEVNULL, text=True, bufsize=1)
        for line in p.stdout:
            m = re.search(r'time=([\d.]+) ms', line)
            if m or 'no answer' in line:
                with self.lock:
                    self.samples.append(float(m.group(1)) if m else None)

    def take(self):
        with self.lock:
            s, self.samples = self.samples, []
        return s


def ping_text(s):
    if not s:
        return 'no samples'
    ok = sorted(x for x in s if x is not None)
    loss = 100.0 * (len(s) - len(ok)) / len(s)
    if not ok:
        return f'loss {loss:5.1f}%  (no replies)'
    p95 = ok[min(len(ok) - 1, int(0.95 * len(ok)))]
    return f'loss {loss:5.1f}%  rtt med {statistics.median(ok):5.1f}  p95 {p95:6.1f}  max {ok[-1]:6.1f} ms'


def laptop_wifi(dev):
    out = subprocess.run(['iw', 'dev', dev, 'station', 'dump'], capture_output=True, text=True).stdout
    g = lambda k: (re.search(rf'{k}:\s*(-?\d+)', out) or [None, None])[1]   # noqa: E731
    br = re.search(r'tx bitrate:\s*([\d.]+)', out)
    return {'signal': g('signal'), 'retries': int(g('tx retries') or 0), 'failed': int(g('tx failed') or 0),
            'bitrate': br.group(1) if br else '?'}


class MqttLoad(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.v = {}

    def run(self):
        import paho.mqtt.client as mqtt
        c = mqtt.Client(client_id='wifi_watch', clean_session=True)
        c.on_connect = lambda cl, *_: cl.subscribe([('$SYS/broker/load/bytes/+/1min', 0),
                                                    ('$SYS/broker/clients/connected', 0)])
        c.on_message = lambda _c, _u, m: self.v.__setitem__(m.topic.split('/')[-2] if 'bytes' in m.topic else 'clients',
                                                            m.payload.decode())
        c.connect('localhost', 1883, 30)
        c.loop_forever()


class RobotWifi(threading.Thread):
    def __init__(self, robots):
        super().__init__(daemon=True)
        self.robots, self.v = robots, {}

    def run(self):
        while True:
            for r in self.robots:
                cmd = (f'source {COMMON} >/dev/null 2>&1; load_credentials >/dev/null 2>&1; '
                       f'rsh {r} {IPS[r]} "cat /proc/net/wireless" 2>/dev/null')
                try:
                    out = subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, timeout=15).stdout
                    m = re.search(r'^\s*(\w+):\s+\S+\s+([\d.]+)\s+(-?[\d.]+)', out, re.M)
                    self.v[r] = f'{m.group(1)} quality {m.group(2).rstrip(".")}/70 level {m.group(3).rstrip(".")} dBm' \
                        if m else 'no wifi stats'
                except subprocess.TimeoutExpired:
                    self.v[r] = 'ssh timeout'
            time.sleep(30)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--robots', default='limo1,hiwonder1,hiwonder2,turtlebot1')
    ap.add_argument('--period', type=float, default=10.0)
    ap.add_argument('--dev', default='wlp6s0')
    ap.add_argument('--log', default='')
    a = ap.parse_args()
    robots = [r for r in a.robots.split(',') if r]
    hosts = ['internet', 'router'] + robots        # internet = the router's uplink to KLE Tech (only for the record:
                                                   # nothing in the fleet needs it - time, MQTT, ROS all stay on the LAN)
    pingers = {h: Pinger(IPS[h]) for h in hosts}
    for p in pingers.values():
        p.start()
    mq, rw = MqttLoad(), RobotWifi(robots)
    mq.start()
    rw.start()
    log = open(a.log, 'a', buffering=1) if a.log else None
    last = laptop_wifi(a.dev)
    while True:
        time.sleep(a.period)
        now = laptop_wifi(a.dev)
        lines = [f'=== {time.strftime("%H:%M:%S")}  laptop wifi signal {now["signal"]} dBm, tx {now["bitrate"]} Mbit/s, '
                 f'retries +{now["retries"] - last["retries"]}, failed +{now["failed"] - last["failed"]} | '
                 f'MQTT in {float(mq.v.get("received", 0)) / 60 / 1024:.1f} KB/s out '   # $SYS load = per MINUTE
                 f'{float(mq.v.get("sent", 0)) / 60 / 1024:.1f} KB/s, '
                 f'{mq.v.get("clients", "?")} clients']
        last = now
        for h in hosts:
            lines.append(f'  {h:<11} {ping_text(pingers[h].take())}' + (f'  | {rw.v[h]}' if h in rw.v else ''))
        text = '\n'.join(lines)
        print(text, flush=True)
        if log:
            log.write(text + '\n')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
