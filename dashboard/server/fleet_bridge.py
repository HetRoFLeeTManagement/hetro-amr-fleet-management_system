#!/usr/bin/env python3
"""Fleet bridge for the dashboard. Spawned by control-server.mjs in the zenoh0 environment (client of the
laptop router); JSON lines out on stdout, JSON commands in on stdin.

1. Robot telemetry (read-only, every robot's own topics, works without RMF): pose (TF map -> base frame,
   falling back to amcl_pose), AMCL covariance -> localization confidence, odometry speed, battery voltage
   -> % (same voltage maps as the RMF fleet adapters), topic rates.            -> {"kind": "telemetry"}
2. The Open-RMF task flow (read-only): task requests, dispatcher responses, bid notices, fleet bids,
   dispatch decisions, task states (with the route legs), fleet states, adapter heartbeats.
                                                                              -> {"kind": "rmf"}
3. Task generation, the SAME mechanism as ~/ros2_fleet/scripts/tasks/wms_v2.py: one patrol (or delivery) `dispatch_task_request` per
   entry, request_id "wms_<prefix>_<uuid[:8]>", requester "wms", ApiRequest on /task_api_requests with
   RELIABLE + TRANSIENT_LOCAL, published by a short-lived publisher (created, 1 s for discovery, publish,
   closed) exactly like the script - a long-lived latched publisher would replay old requests to a
   restarted dispatcher (its duplicate check only lives in memory).           <- {"cmd": "submit"|"cancel"}
"""
import json
import math
import os
import queue
import re
import sys
import threading
import time
import uuid
from collections import deque
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from action_msgs.srv import CancelGoal
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatusArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, BatteryState
from std_msgs.msg import UInt16, String, Header
from std_srvs.srv import Trigger
from rmf_task_msgs.msg import ApiRequest, ApiResponse, BidNotice, BidResponse, DispatchStates
from rmf_traffic_msgs.msg import ItinerarySet, ItineraryExtend, ItineraryClear, Participants
import tf2_ros

try:
    from limo_msgs.msg import LimoStatus
except ImportError:  # laptop without ~/ros2_fleet sourced: Limo battery just stays unknown
    LimoStatus = None

# Same values as ~/ros2_fleet/src/*_rmf_fleet (RobotClientAPI.py / *_fleet_config.yaml battery_voltage_map).
ROBOTS = {
    'limo1': dict(base='limo1_base_link', battery=('/limo1/status', 'limo'), v=(9.9, 12.6)),
    'limo2': dict(base='limo2_base_footprint', battery=('/limo2_status', 'limo'), v=(9.9, 12.6)),
    'hiwonder1': dict(base='hiwonder1_base_footprint', battery=('/hiwonder1/battery_status', 'mv'), v=(6.9, 8.4)),
    'hiwonder2': dict(base='hiwonder2_base_footprint', battery=('/hiwonder2/battery_status', 'mv'), v=(6.9, 8.4)),
    'turtlebot1': dict(base='turtlebot1_base_footprint', battery=('/turtlebot1/battery_state', 'state'), v=(11.0, 12.6)),
}
# Robots with a payload mechanism served by ~/esp32_jack/jack_server.py (2026-10-08: limo2 screw jack).
JACK_ROBOTS = ('limo2',)
JACK_ACTIONS = ('jog_up', 'jog_down', 'jog_stop', 'up', 'down', 'mark_down', 'mark_up', 'home')
TICK_S = 0.1           # output rate (10 Hz); the browser replays the samples on their TF stamps
ONLINE_S = 3.0         # a robot is "online" while its odom or scan arrived within this window
RATE_WINDOW_S = 3.0

LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Rate:
    def __init__(self):
        self.t = deque()

    def hit(self, now):
        self.t.append(now)

    def hz(self, now):
        while self.t and now - self.t[0] > RATE_WINDOW_S:
            self.t.popleft()
        if len(self.t) < 2:
            return 0.0
        span = max(now - self.t[0], 1e-3)
        return round((len(self.t) - 1) / span, 1)


class Telemetry(Node):
    def __init__(self):
        super().__init__('dashboard_fleet_bridge')
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.s = {}
        for name, cfg in ROBOTS.items():
            st = self.s[name] = dict(amcl=None, odom=None, volts=None, nav=None, last={}, rates={})
            for topic in ('odom', 'scan', 'amcl_pose', 'battery'):
                st['rates'][topic] = Rate()
            self.create_subscription(Odometry, f'/{name}/odom', lambda m, n=name: self.on_odom(n, m), qos_profile_sensor_data)
            self.create_subscription(LaserScan, f'/{name}/scan', lambda m, n=name: self.seen(n, 'scan'), qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped, f'/{name}/amcl_pose', lambda m, n=name: self.on_amcl(n, m), LATCHED)
            # Nav2's action status: the dashboard clears a manual-goal arrow when that goal ends (any result)
            self.create_subscription(GoalStatusArray, f'/{name}/navigate_to_pose/_action/status',
                                     lambda m, n=name: self.on_nav_status(n, m), LATCHED)
            topic, kind = cfg['battery']
            if kind == 'limo' and LimoStatus is not None:
                self.create_subscription(LimoStatus, topic, lambda m, n=name: self.on_volts(n, m.battery_voltage), qos_profile_sensor_data)
            elif kind == 'mv':
                self.create_subscription(UInt16, topic, lambda m, n=name: self.on_volts(n, m.data / 1000.0), qos_profile_sensor_data)
            elif kind == 'state':
                self.create_subscription(BatteryState, topic, lambda m, n=name: self.on_volts(n, float(m.voltage)), qos_profile_sensor_data)
        for name in JACK_ROBOTS:
            self.s[name]['jack'] = None
            self.create_subscription(String, f'/{name}/jack_state',
                                     lambda m, n=name: self.s[n].__setitem__('jack', (m.data, self.now())), LATCHED)
        # VDA 5050 mode only: the laptop's vda5050_listener reports every robot's MQTT link once a second
        # (online, connection ONLINE/OFFLINE/CONNECTIONBROKEN, last_heard_s, lost_messages, errors, orderId ...).
        self.vda = None
        self.create_subscription(String, '/vda5050/robot_states', self.on_vda_states, 10)
        self.create_timer(TICK_S, self.emit)

    def on_vda_states(self, m):
        try:
            self.vda = (json.loads(m.data).get('robots') or {}, self.now())
        except ValueError:
            pass

    def now(self):
        return time.monotonic()

    def seen(self, name, topic):
        t = self.now()
        self.s[name]['last'][topic] = t
        self.s[name]['rates'][topic].hit(t)

    def on_odom(self, name, m):
        self.seen(name, 'odom')
        tw = m.twist.twist
        self.s[name]['odom'] = dict(v=math.hypot(tw.linear.x, tw.linear.y) * (1 if tw.linear.x >= -1e-3 else -1),
                                    vx=tw.linear.x, vy=tw.linear.y, w=tw.angular.z)

    def on_amcl(self, name, m):
        self.seen(name, 'amcl_pose')
        p = m.pose.pose
        c = m.pose.covariance
        sxy = math.sqrt(max(0.0, (c[0] + c[7]) / 2.0))
        syaw = math.sqrt(max(0.0, c[35]))
        # 100 % = AMCL is certain; 0 % = spread of ~0.5 m (the initial-pose spread) or ~1 rad.
        # An all-zero covariance is AMCL echoing the initial pose before its first filter update
        # (it only updates after ~0.10 m / 0.1 rad of motion) - that is "not estimated yet", not 100 %.
        initial = bool(max(abs(float(c[0])), abs(float(c[7])), abs(float(c[35]))) < 1e-9)  # ~0 up to float noise (seen: 4e-14)
        score = None if initial else round(100 * max(0.0, 1.0 - sxy / 0.5) * max(0.0, 1.0 - syaw / 1.0))
        self.s[name]['amcl'] = dict(x=p.position.x, y=p.position.y, yaw=yaw_of(p.orientation),
                                    sxy=round(sxy, 3), syaw=round(syaw, 3), score=score, initial=initial,
                                    at=time.time())

    def on_nav_status(self, name, m):
        # newest goal (by accept time) + its status: 1 accepted, 2 executing, 3 canceling, 4 succeeded, 5 canceled, 6 aborted
        if not m.status_list:
            return
        g = max(m.status_list, key=lambda x: (x.goal_info.stamp.sec, x.goal_info.stamp.nanosec))
        self.s[name]['nav'] = dict(goal=bytes(bytearray(g.goal_info.goal_id.uuid)).hex()[:12], status=int(g.status))

    def on_volts(self, name, volts):
        self.seen(name, 'battery')
        self.s[name]['volts'] = volts

    def pose(self, name):
        try:
            t = self.tf.lookup_transform('map', ROBOTS[name]['base'], rclpy.time.Time())
            age = (self.get_clock().now() - rclpy.time.Time.from_msg(t.header.stamp)).nanoseconds / 1e9
            tr = t.transform
            stamp = t.header.stamp.sec * 1000 + t.header.stamp.nanosec / 1e6
            return dict(x=round(tr.translation.x, 4), y=round(tr.translation.y, 4), yaw=round(yaw_of(tr.rotation), 4),
                        src='tf', age=round(age, 2), stamp=round(stamp, 1))
        except Exception:
            a = self.s[name]['amcl']
            return dict(x=a['x'], y=a['y'], yaw=a['yaw'], src='amcl_pose', age=None, stamp=None) if a else None

    def pose_speed(self, name):
        """Zenoh select mode (2026-12-13): odom stays on the robot, so the dashboard showed 0.00 m/s while robots drove.
        Speed from the map->base TF pose over ~1 s instead (v signed by heading, w from yaw change)."""
        p = self.pose(name)
        if not p:
            return None
        now = self.now()
        h = self.s[name].setdefault('ptrail', deque(maxlen=20))
        h.append((now, p['x'], p['y'], p['yaw']))
        old = next((q for q in h if now - q[0] <= 1.2), None)
        if not old or now - old[0] < 0.4:
            return None
        dt = now - old[0]
        dx, dy = p['x'] - old[1], p['y'] - old[2]
        v = math.hypot(dx, dy) / dt
        if dx * math.cos(p['yaw']) + dy * math.sin(p['yaw']) < 0:
            v = -v
        w = math.atan2(math.sin(p['yaw'] - old[3]), math.cos(p['yaw'] - old[3])) / dt
        return dict(v=round(v, 3), vx=round(v, 3), vy=0.0, w=round(w, 3), src='tf')

    def emit(self):
        now = self.now()
        out = {}
        for name, cfg in ROBOTS.items():
            st = self.s[name]
            # Gone for a while: forget the old session so a restart never shows stale AMCL/battery values.
            if st['last'] and now - max(st['last'].values()) > 10 and (st['amcl'] or st['volts'] is not None):
                st.update(amcl=None, odom=None, volts=None)
            fresh = [now - st['last'][k] for k in ('odom', 'scan', 'battery') if k in st['last']]
            online = bool(fresh) and min(fresh) < ONLINE_S
            if not online:
                # Zenoh select mode (2026-11-30): odom/scan stay on the robot; its own TF (live position) and its
                # battery/status still reach the laptop, so a fresh map->base TF also means the robot is up.
                p = self.pose(name)
                online = bool(p) and p.get('src') == 'tf' and p.get('age') is not None and p['age'] < ONLINE_S
            volts = st['volts']
            soc = None
            if volts is not None:
                lo, hi = cfg['v']
                soc = round(100 * max(0.0, min(1.0, (volts - lo) / (hi - lo))), 1)
            last_any = max(st['last'].values()) if st['last'] else None
            out[name] = dict(
                online=online,
                lastSeenS=None if last_any is None else round(now - last_any, 1),
                pose=self.pose(name) if online else None,
                amcl=st['amcl'],
                odom=(st['odom'] if online and now - st['last'].get('odom', 0) < ONLINE_S else self.pose_speed(name)) if online else None,
                battery=None if volts is None else dict(volts=round(volts, 2), soc=soc,
                                                        stale=now - st['last'].get('battery', 0) > 10),
                topics={k: r.hz(now) for k, r in st['rates'].items()},
                nav=st['nav'],
            )
            if name in JACK_ROBOTS:
                j = st.get('jack')
                # jack_server publishes at 1 Hz; older than 5 s = server not heard from
                out[name]['jack'] = None if j is None else dict(state=j[0], age=round(now - j[1], 1),
                                                                stale=now - j[1] > 5.0)
        vda = self.vda if self.vda and now - self.vda[1] < 5.0 else None
        if vda:
            for name, v in vda[0].items():
                if name in out:
                    out[name]['vda'] = dict(online=bool(v.get('online')), connection=v.get('connection'),
                                            lastHeardS=v.get('last_heard_s'), lost=v.get('lost_messages'),
                                            errors=[e.get('type') or e.get('description') for e in (v.get('errors') or [])][:3],
                                            orderId=v.get('orderId'), driving=v.get('driving'))
        emit({'kind': 'telemetry', 't': time.time(), 'robots': out,
              # the listener's report arrives = the laptop's VDA 5050 listener is alive and on the graph
              'vdaListenerS': None if not self.vda else round(now - self.vda[1], 1)})



_out_lock = threading.Lock()


GOAL_WAIT_S = 3.0  # dashboard Nav2 goal: how long to wait for the action server to be discovered

def emit(obj):
    line = json.dumps(obj, separators=(',', ':'))
    with _out_lock:
        sys.stdout.write(line + '\n')
        sys.stdout.flush()


# --------------------------------------------------------------------------- Open-RMF task flow

def make_patrol(places, rounds=1):
    """Verbatim from ~/ros2_fleet/scripts/tasks/wms_v2.py."""
    return {
        "type": "dispatch_task_request",
        "request": {
            "category": "patrol",
            "description": {
                "places": places,
                "rounds": rounds
            },
            "requester": "wms"
        }
    }


def make_delivery(pickup, dropoff, sku, quantity, handler):
    """RMF delivery (rmf_fleet_adapter schemas/task_description__delivery.json): the robot loads at the pick-up
    place (dispenser handshake, e.g. limo2 jack UP) and unloads at the drop-off place (ingestor, jack DOWN).
    Fleets bid only if their capability check accepts the payload (limo2_fleet payload_capability.py)."""
    payload = [{"sku": sku, "quantity": quantity}]
    # handler is optional in RMF's schema: without it the winning fleet uses its own mechanism
    pickup = {"place": pickup, "payload": payload, **({"handler": handler} if handler else {})}
    dropoff = {"place": dropoff, "payload": payload, **({"handler": handler} if handler else {})}
    return {
        "type": "dispatch_task_request",
        "request": {
            "category": "delivery",
            "description": {
                "pickup": pickup,
                "dropoff": dropoff
            },
            "requester": "wms"
        }
    }


def places_of(desc):
    """Places of a task description: patrol {places: [...]}, delivery {pickup: {place}, dropoff: {place}}."""
    if not isinstance(desc, dict):
        return []
    if 'pickup' in desc or 'dropoff' in desc:
        return [str((desc.get(k) or {}).get('place')) for k in ('pickup', 'dropoff') if (desc.get(k) or {}).get('place') is not None]
    return [str(p) for p in desc.get('places', [])]


WMS_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
DISCOVERY_WAIT_S = 1.0   # wms_v2.py: time.sleep(1.0) after creating the publisher
PUBLISHER_LINGER_S = 5.0  # then the script exits; we close the publisher after this
# The dispatcher subscribes to /task_api_requests with keep_last(10): a burst of more than 10 requests loses the
# oldest ones (seen live: 41 sent at once, only the last 10 answered). So requests go out one every PACE_S, and
# any request still unanswered after RETRY_S is sent again with the SAME request_id - the dispatcher keeps
# answered request ids (ApiMemory) and replies to a repeat without creating a second task.
PACE_S = 0.2
RETRY_S = 5.0
MAX_ATTEMPTS = 3
MAX_TASKS = 150
FROM_RE = re.compile(r'from \[(place|graph-wp):([^\]]+)\]')
# 2026-12-01 delivery phases. rmf_fleet_adapter tasks/Delivery.cpp builds a delivery as two phases:
#   "Pick up"  = Go to [place:P] + "Dispense items (pallet)"  -> /dispenser_requests -> payload_handler -> jack UP
#   "Drop Off" = Go to [place:D] + "Ingest items (pallet)"    -> /ingestor_requests  -> payload_handler -> jack DOWN
# The jack stays UP between the two (nothing commands it). The stage is read from those event statuses.
ACTIVE_EV = ('underway', 'delayed', 'blocked')     # 'standby' = not started yet
FAILED_EV = ('failed', 'error')
DELIVERY_STAGE_TEXT = {
    'to_pickup': 'Going to pick-up {pick}',
    # 2026-12-14: limo2 load = shelf_pick (dock under the shelf + jack UP), unload = shelf_drop (jack DOWN + reverse out)
    'loading': 'Loading at {pick} - docking under the shelf + jack UP',
    'carrying': 'Carrying the shelf to drop-off {drop} - jack UP',
    'unloading': 'Unloading at {drop} - jack DOWN + reversing out',
    'delivered': 'Delivered at {drop} - jack DOWN',
    'load_failed': 'Load failed at {pick} (shelf pick did not finish)',
    'unload_failed': 'Unload failed at {drop} (shelf drop did not finish)',
}


def delivery_stage(d):
    """to_pickup / loading / carrying / unloading / delivered / load_failed / unload_failed, or None."""
    item = {}
    for ph in (d.get('phases') or {}).values():
        for ev in (ph.get('events') or {}).values():
            name = str(ev.get('name') or '')
            if name.startswith('Dispense items'):
                item['pick'] = str(ev.get('status') or '')
            elif name.startswith('Ingest items'):
                item['drop'] = str(ev.get('status') or '')
    status = str(d.get('status') or '')
    pick, drop = item.get('pick'), item.get('drop')
    if status in ('canceled', 'killed'):
        return None                                    # the card shows CANCELLED itself
    if pick in FAILED_EV:
        return 'load_failed'
    if drop in FAILED_EV:
        return 'unload_failed'
    if drop == 'completed' or (status == 'completed' and pick == 'completed'):
        return 'delivered'
    if drop in ACTIVE_EV:
        return 'unloading'
    if pick == 'completed':
        return 'carrying'
    if pick in ACTIVE_EV:
        return 'loading'
    if status in ('underway', 'standby', 'queued', 'blocked', 'delayed'):
        return 'to_pickup'
    return None


MOVE_RE = re.compile(r'Move to \[(place|graph-wp):([^\]]+)\]\s*<\s*([-\d.e+]+)\s+([-\d.e+]+)\s+([-\d.e+]+)\s*>')
DISPATCH_STATUS = {0: 'uninitialized', 1: 'queued', 2: 'selected', 3: 'dispatched', 4: 'failed_to_assign', 5: 'canceled_in_flight'}


def now_ms():
    return int(time.time() * 1000)


def err_text(e):
    """RMF errors arrive as dicts or as JSON strings like {"category":..,"code":..,"detail":..}."""
    if isinstance(e, str):
        try:
            e = json.loads(e)
        except ValueError:
            return e
    if isinstance(e, dict):
        return str(e.get('detail') or e.get('category') or e)
    return str(e)


LOST_QUIET_MS = 60_000  # mark_lost: no task state from the adapter for this long
# 2026-12-13: a fleet adapter that restarts forgets its old task queue; the dispatcher still lists those tasks as
# dispatched to it, and the new adapter ignores their awards ("award ... before receiving BidNotice"). A fleet whose
# fleet_state comes back after ADAPTER_GAP_MS starts a new epoch; its open tasks with no task state from the new
# adapter within ORPHAN_GRACE_MS are closed as lost.
ADAPTER_GAP_MS = 8_000
ORPHAN_GRACE_MS = 15_000


class RmfFlow:
    """Joins every RMF message about a task into one record, keyed by the request_id when we saw the request
    (otherwise the RMF task id), so a task keeps the same key from generation to completion."""

    def __init__(self, node: Node):
        self.node = node
        self.tasks = {}        # key -> record
        self.by_task_id = {}   # RMF task id -> key
        self.fleets = {}       # fleet -> {'robots': {...}, 'at': ms}
        self.heartbeat = {}    # fleet -> ms
        self.dirty = True
        self.batches = []      # pending short-lived publishers
        self.pending = {}      # request_id -> {msg, attempts, sent_at}: requests awaiting the dispatcher's answer
        self.commands = queue.Queue()
        self.manual_pubs = {}     # topic -> publisher (manual pose estimate / Nav2 goal)
        self.estopped = {}        # robot -> {'fleet', 'task_id', 'token', 'at'}: software E-STOP in force
        # 2026-11-28: the E-STOP set survives a bridge restart (it used to be memory only, so a restarted bridge showed
        # an E-STOPPED robot as free while RMF still had its commission off - or a restarted adapter had it back on).
        self.estop_file = Path(os.environ.get('ROS2_FLEET', str(Path(__file__).resolve().parents[3]))) / 'dashboard_data' / 'estop_state.json'
        self.estop_asserted = {}  # robot -> monotonic time commission-off was last (re)sent
        self.estop_load()
        self.missing = {}         # task_id -> consecutive /dispatch_states without it (dispatcher restart detection)
        self.fleet_epoch = {}     # fleet -> ms when its fleet_state came back after a gap (adapter restarted)
        self.started = now_ms()
        self.replay_pruned = False
        self.control_reqs = {}    # request_id -> (kind, robot): interrupt / commission requests awaiting an answer
        self.control_pubs = []    # [(publisher, close_at)] immediate transient-local publishers
        self.estop_errors = []
        self.cancel_clients = {}  # robot -> navigate_to_pose cancel service client
        # 2026-12-13: dashboard Nav2 goals go through the navigate_to_pose ACTION (allowed over Wi-Fi in Zenoh select,
        # bridged in VDA mode, acknowledged by Nav2). The old one-shot /<r>/goal_pose publish was blocked by the Zenoh
        # select allow-list and could be lost on a brand-new publisher before discovery matched it.
        self.nav_clients = {}     # robot -> NavigateToPose action client
        self.goal_waits = []      # goals waiting (max GOAL_WAIT_S) for the action server to be discovered
        # pose-estimate publishers created up front so discovery is done before the first click
        for r in ROBOTS:
            self.pub(f'/{r}/initialpose', PoseWithCovarianceStamped)
        self.trace_sub = None     # /vda5050/trace subscription, only while the developer view shows it
        self.jack_clients = {}    # /<robot>/jack_* service -> Trigger client
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(ApiRequest, '/task_api_requests', self.on_request, latched)
        node.create_subscription(ApiResponse, '/task_api_responses', self.on_response, latched)
        node.create_subscription(BidNotice, '/rmf_task/bid_notice', self.on_bid_notice, reliable)
        node.create_subscription(BidResponse, '/rmf_task/bid_response', self.on_bid_response, reliable)
        # rmf_task_dispatcher publishes /dispatch_states RELIABLE + VOLATILE: a TRANSIENT_LOCAL subscription is
        # incompatible and received nothing ("offering incompatible QoS", found 2026-10-14)
        node.create_subscription(DispatchStates, '/dispatch_states', self.on_dispatch, reliable)
        node.create_subscription(String, '/task_state_update', self.on_task_state, latched)
        node.create_subscription(String, '/fleet_state_update', self.on_fleet_state, latched)
        node.create_subscription(Header, '/rmf_fleet_heartbeat', self.on_heartbeat, qos_profile_sensor_data)
        # The plans RMF actually made: each robot's itinerary in the traffic schedule (lanes it will drive).
        self.participants = {}  # schedule participant id -> robot name
        self.plans = {}         # robot -> {'plan': id, 'points': [[x, y], ...], 'at': ms}
        node.create_subscription(Participants, '/rmf_traffic/participants', self.on_participants, latched)
        traffic = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(ItinerarySet, '/rmf_traffic/itinerary_set', self.on_itinerary_set, traffic)
        node.create_subscription(ItineraryExtend, '/rmf_traffic/itinerary_extend', self.on_itinerary_extend, traffic)
        node.create_subscription(ItineraryClear, '/rmf_traffic/itinerary_clear', self.on_itinerary_clear, traffic)
        node.create_timer(0.05, self.pump)
        node.create_timer(0.5, self.flush)
        node.create_timer(5.0, self.estop_tick)
        self.last_flush = 0.0
        threading.Thread(target=self.read_stdin, daemon=True).start()

    # ---- records
    def record(self, key, **init):
        r = self.tasks.get(key)
        if r is None:
            r = self.tasks[key] = dict(key=key, task_id=None, request_id=None, places=[], requester=None, category='patrol',
                                       origin='external', created=now_ms(), updated=now_ms(), times={}, timeline=[],
                                       bids={}, bid_window_s=None, dispatch=None, response=None, state=None, legs=[],
                                       waiting=None, assigned=None, start=None, stage=None)
            self.trim()
        r.update({k: v for k, v in init.items() if v is not None})
        return r

    def link(self, task_id, request_id=None):
        """Key for an RMF task id (creating the record if this is the first time we hear about it)."""
        if task_id in self.by_task_id:
            return self.tasks.get(self.by_task_id[task_id]) or self.record(self.by_task_id[task_id], task_id=task_id)
        key = request_id if request_id and request_id in self.tasks else (request_id or task_id)
        r = self.record(key, task_id=task_id)
        self.by_task_id[task_id] = key
        return r

    def event(self, r, stage, text):
        t = now_ms()
        r['timeline'].append(dict(at=t, stage=stage, text=text))
        del r['timeline'][:-40]
        r['times'].setdefault(stage, t)
        r['updated'] = t
        self.dirty = True

    def trim(self):
        if len(self.tasks) <= MAX_TASKS:
            return
        for key, _ in sorted(self.tasks.items(), key=lambda kv: kv[1]['updated'])[:len(self.tasks) - MAX_TASKS]:
            rec = self.tasks.pop(key)
            if rec.get('task_id'):
                self.by_task_id.pop(rec['task_id'], None)

    # ---- subscriptions
    def on_request(self, msg):
        try:
            j = json.loads(msg.json_msg)
        except ValueError:
            return
        if j.get('type') == 'dispatch_task_request':
            if msg.request_id in self.tasks and self.tasks[msg.request_id]['times'].get('generated'):
                return  # our own request echoed back, or a latched repeat
            req = j.get('request', {})
            desc = req.get('description', {})
            r = self.record(msg.request_id, request_id=msg.request_id, places=places_of(desc),
                            requester=req.get('requester'), category=req.get('category', 'patrol'),
                            origin='external' if not msg.request_id.startswith(('wms_', 'dashboard_')) else None)
            self.event(r, 'generated', f"Task generated by {r['requester'] or '?'}: {' → '.join(r['places']) or req.get('category')}")
        elif j.get('type') == 'cancel_task_request':
            key = self.by_task_id.get(j.get('task_id'))
            if key in self.tasks:
                self.event(self.tasks[key], 'cancel_requested', 'Cancel requested')

    def on_response(self, msg):
        try:
            j = json.loads(msg.json_msg)
        except ValueError:
            return
        if msg.request_id in self.control_reqs:
            kind, robot = self.control_reqs.pop(msg.request_id)
            # robot_commission_response nests its result: {"commission": {"success": ..., "errors": [...]}}
            res = j.get('commission', j) if kind == 'commission' else j
            ok = bool(res.get('success'))
            j = res
            if kind == 'interrupt' and ok and robot in self.estopped:
                self.estopped[robot]['token'] = j.get('token')
                self.estop_save()
            if not ok:
                self.estop_errors.append(f"{robot}: {kind} rejected: {'; '.join(err_text(e) for e in j.get('errors', [])) or '?'}")
                del self.estop_errors[:-10]
            self.dirty = True
            return
        if 'state' not in j and 'success' in j and msg.request_id not in self.tasks:
            return  # response to a cancel or another API call
        task_id = (j.get('state') or {}).get('booking', {}).get('id')
        if task_id:
            r = self.link(task_id, msg.request_id)
            r['request_id'] = r['request_id'] or msg.request_id
        elif msg.request_id in self.tasks:
            r = self.tasks[msg.request_id]
        else:
            return
        if r['response']:
            return
        st = j.get('state') or {}
        if not r['places'] and isinstance(st.get('detail'), dict):
            # request not seen (bridge started later): the response repeats the description
            r['places'] = places_of(st['detail'])
            r['category'] = st.get('category', r['category'])
            if (msg.request_id or '').startswith('wms_dash'):
                r['origin'] = 'operator'
        errors = [err_text(e) for e in j.get('errors', [])]
        errors += [err_text(e) for e in (j.get('state') or {}).get('dispatch', {}).get('errors', [])]
        r['response'] = dict(success=bool(j.get('success')), errors=errors, at=now_ms())
        if j.get('success'):
            self.event(r, 'accepted', f"Dispatcher accepted the request as {task_id} (queued for auction)")
        else:
            self.event(r, 'rejected', 'Dispatcher rejected the request: ' + ('; '.join(errors) or 'no reason given'))

    def on_bid_notice(self, msg):
        try:
            req = json.loads(msg.request)
        except ValueError:
            req = {}
        r = self.link(msg.task_id)
        if not r['places']:
            r['places'] = places_of(req.get('description') or {})
            r['category'] = req.get('category', r['category'])
            r['requester'] = r['requester'] or req.get('requester')
        r['bid_window_s'] = msg.time_window.sec + msg.time_window.nanosec / 1e9
        if 'auction' not in r['times']:
            self.event(r, 'auction', f"Auction opened: fleets have {r['bid_window_s']:.1f} s to bid")

    def on_bid_response(self, msg):
        r = self.link(msg.task_id)
        p = msg.proposal
        fleet = p.fleet_name or f'fleet #{len(r["bids"]) + 1}'
        finish = p.finish_time.sec * 1000 + p.finish_time.nanosec // 1_000_000 if msg.has_proposal else None
        r['bids'][fleet] = dict(fleet=fleet, robot=p.expected_robot_name or None, has_proposal=msg.has_proposal,
                                cost=(p.new_cost - p.prev_cost) if msg.has_proposal else None,
                                new_cost=p.new_cost, prev_cost=p.prev_cost, finish=finish,
                                errors=[err_text(e) for e in msg.errors], at=now_ms())
        if msg.has_proposal:
            # The dispatcher (QuickestFinishEvaluator) awards the bid with the earliest finish time.
            eta = (finish - now_ms()) / 1000
            self.event(r, 'bid', f"{fleet} bid {p.expected_robot_name}: finishes in {eta:.0f} s (cost {p.new_cost - p.prev_cost:.1f})")
        else:
            self.event(r, 'bid', f"{fleet} did not bid" + (f": {'; '.join(err_text(e) for e in msg.errors)}" if msg.errors else ''))

    def on_dispatch(self, msg):
        self.mark_lost({d.task_id for d in list(msg.active) + list(msg.finished)})
        # 'finished' is the dispatcher's history (up to 100 past dispatches, re-sent every 2 s): an id we do not know
        # is an old task from before this bridge started - only adopt it when a robot is running it right now
        running = {st.get('task_id') for v in self.fleets.values() for st in (v.get('robots') or {}).values() if isinstance(st, dict)}
        for d in list(msg.active) + [d for d in msg.finished if d.task_id in self.by_task_id or d.task_id in running]:
            r = self.link(d.task_id)
            status = DISPATCH_STATUS.get(d.status, str(d.status))
            new = dict(status=status, fleet=d.assignment.fleet_name or None,
                       robot=d.assignment.expected_robot_name or None, errors=[err_text(e) for e in d.errors])
            if r['dispatch'] == new or r.get('lost_reason'):
                continue  # (an orphan closed by mark_orphans stays closed although the dispatcher still lists it)
            old = (r['dispatch'] or {}).get('status')
            r['dispatch'] = new
            if status == old:
                continue
            if status == 'selected':
                self.event(r, 'awarded', f"Awarded to {new['fleet']} → {new['robot']}")
            elif status == 'dispatched':
                if 'awarded' not in r['times']:
                    self.event(r, 'awarded', f"Awarded to {new['fleet']} → {new['robot']}")
                self.event(r, 'dispatched', f"Dispatched to {new['fleet']} (robot {new['robot']})")
            elif status == 'failed_to_assign':
                self.event(r, 'failed', 'No fleet could take it: ' + ('; '.join(new['errors']) or 'no valid bids'))
            elif status == 'canceled_in_flight':
                self.event(r, 'canceled', 'Canceled during the auction')

    def mark_lost(self, known):
        """A task RMF had dispatched that the dispatcher no longer lists (active or finished) - the dispatcher was
        restarted and forgot it - is closed as cancelled, so its card does not stay 'Dispatched' for ever."""
        for task_id, key in list(self.by_task_id.items()):
            r = self.tasks.get(key)
            if not r or task_id in known or not r['dispatch']:
                self.missing.pop(task_id, None)
                continue
            if any(k in r['times'] for k in ('completed', 'failed', 'canceled')):
                continue
            # a restarted dispatcher forgets tasks its fleet adapters are still running: only close a task whose
            # adapter has gone quiet about it too
            if now_ms() - r.get('state_at', 0) < LOST_QUIET_MS:
                self.missing.pop(task_id, None)
                continue
            self.missing[task_id] = self.missing.get(task_id, 0) + 1
            if self.missing[task_id] >= 3:  # ~6 s of dispatch_states (published every 2 s) without it
                self.missing.pop(task_id, None)
                r['dispatch'] = dict(r['dispatch'], status='lost')
                self.event(r, 'canceled', 'No longer known to RMF (task dispatcher restarted) - closed')

    def on_task_state(self, msg):
        try:
            d = json.loads(msg.data).get('data', {})
        except ValueError:
            return
        task_id = (d.get('booking') or {}).get('id')
        if not task_id:
            return
        r = self.link(task_id)
        r['state_at'] = now_ms()
        booking = d.get('booking') or {}
        if r['requester'] is None:
            r['requester'] = booking.get('requester')
        if r['category'] == 'patrol' and d.get('category') and r['origin'] == 'external' and not r['places']:
            r['category'] = str(d.get('category')).lower()
        if r['origin'] == 'external' and not r['request_id'] and not booking.get('requester'):
            r['origin'] = 'system'  # robot's own finishing task (go to charger) etc.
        a = d.get('assigned_to') or {}
        r['assigned'] = dict(fleet=a.get('group'), robot=a.get('name')) if a.get('name') else r['assigned']
        status = d.get('status')
        prev = (r['state'] or {}).get('status')
        legs, waiting = [], None
        for ph in (d.get('phases') or {}).values():
            for ev in sorted((ph.get('events') or {}).values(), key=lambda e: int(e.get('id', 0))):
                name = ev.get('name', '')
                fm = FROM_RE.search(ev.get('detail') or '')
                if fm and not r['start']:
                    r['start'] = dict(kind=fm.group(1), target=fm.group(2))
                m = MOVE_RE.search(name)
                if m:
                    legs.append(dict(kind=m.group(1), target=m.group(2), x=float(m.group(3)), y=float(m.group(4)),
                                     yaw=float(m.group(5)), status=ev.get('status')))
                elif name.startswith('Wait for traffic') and ev.get('status') == 'underway':
                    who = sorted(set(re.findall(r'[A-Za-z_][\w]*', ev.get('detail', ''))))
                    waiting = who or ['traffic']
        r['legs'] = legs
        r['waiting'] = waiting
        stage = delivery_stage(d) if str(d.get('category') or r['category']).lower() == 'delivery' else None
        if stage and stage != r.get('stage'):
            p = (r['places'] + ['?', '?'])[:2]
            self.event(r, 'delivery_' + stage, DELIVERY_STAGE_TEXT[stage].format(pick=p[0], drop=p[1]))
        r['stage'] = stage
        r['state'] = dict(status=status, estimate_ms=d.get('estimate_millis'), start=d.get('unix_millis_start_time'),
                          finish=d.get('unix_millis_finish_time'), category=d.get('category'),
                          detail=d.get('detail') if isinstance(d.get('detail'), str) else None)
        r['updated'] = now_ms()
        self.dirty = True
        # The dispatcher also publishes a 'failed' state for tasks nobody won; dispatch_states reports that
        # (with the reason), so only robot-side status changes become timeline events here.
        if status != prev and not (status == 'failed' and not a.get('name')):
            who = f"{a.get('name')} ({a.get('group')})" if a.get('name') else 'the robot'
            text = {
                'queued': f"Queued on {who}",
                'standby': f"Standing by on {who}",
                'underway': f"{who} started executing",
                'completed': f"Completed by {who}",
                'failed': f"Failed on {who}",
                'canceled': 'Canceled',
                'killed': 'Killed',
                'blocked': f"Blocked on {who}",
                'error': f"Error on {who}",
            }.get(status, f"Status: {status}")
            stage = {'underway': 'executing', 'completed': 'completed', 'failed': 'failed', 'error': 'failed',
                     'canceled': 'canceled', 'killed': 'canceled'}.get(status, 'robot_' + str(status))
            self.event(r, stage, text)

    def on_fleet_state(self, msg):
        try:
            d = json.loads(msg.data).get('data', {})
        except ValueError:
            return
        name = d.get('name')
        if name:
            prev = self.fleets.get(name)
            if prev is None or now_ms() - prev['at'] > ADAPTER_GAP_MS:
                self.fleet_epoch[name] = now_ms()
            self.fleets[name] = dict(robots=d.get('robots', {}), at=now_ms())
            self.dirty = True
            self.mark_orphans(name)

    def mark_orphans(self, fleet):
        epoch = self.fleet_epoch.get(fleet)
        if not epoch or now_ms() - epoch < ORPHAN_GRACE_MS:
            return
        for r in self.tasks.values():
            if any(k in r['times'] for k in ('completed', 'failed', 'canceled')):
                continue
            owner = (r.get('assigned') or {}).get('fleet') or (r.get('dispatch') or {}).get('fleet')
            if owner != fleet or (r.get('dispatch') or {}).get('status') == 'lost':
                continue
            if not r.get('created') or r['created'] >= epoch or r.get('state_at', 0) >= epoch:
                continue
            r['dispatch'] = dict(r.get('dispatch') or {}, status='lost')
            r['lost_reason'] = f'lost: {fleet} adapter restarted and dropped its queue - submit it again'
            self.event(r, 'canceled', f'{fleet} adapter restarted and dropped this task - closed (submit it again)')
            self.dirty = True

    def on_heartbeat(self, msg):
        self.heartbeat[msg.frame_id] = now_ms()

    # ---- traffic schedule itineraries (RMF's planned paths)
    def on_participants(self, msg):
        self.participants = {p.id: p.description.name for p in msg.participants}

    @staticmethod
    def route_points(routes):
        pts = []
        for route in routes:
            for wp in route.trajectory.waypoints:
                x, y = round(float(wp.position[0]), 3), round(float(wp.position[1]), 3)
                if not pts or abs(pts[-1][0] - x) > 0.01 or abs(pts[-1][1] - y) > 0.01:
                    pts.append([x, y])
        return pts

    def on_itinerary_set(self, msg):
        name = self.participants.get(msg.participant)
        if name:
            self.plans[name] = dict(plan=int(msg.plan), points=self.route_points(msg.itinerary), at=now_ms())
            self.dirty = True

    def on_itinerary_extend(self, msg):
        name = self.participants.get(msg.participant)
        if name and name in self.plans:
            self.plans[name]['points'] += self.route_points(msg.routes)
            self.plans[name]['at'] = now_ms()
            self.dirty = True

    def on_itinerary_clear(self, msg):
        name = self.participants.get(msg.participant)
        if name and self.plans.pop(name, None) is not None:
            self.dirty = True

    # ---- commands from the dashboard (stdin)
    def read_stdin(self):
        for line in sys.stdin:
            try:
                self.commands.put(json.loads(line))
            except ValueError:
                pass

    def pump(self):
        while not self.commands.empty():
            cmd = self.commands.get()
            try:
                if cmd.get('cmd') == 'submit':
                    self.submit(cmd)
                elif cmd.get('cmd') == 'cancel':
                    self.cancel(cmd)
                elif cmd.get('cmd') in ('initialpose', 'goal', 'cancel_goal'):
                    self.manual(cmd)
                elif cmd.get('cmd') in ('estop', 'release'):
                    self.estop_cmd(cmd)
                elif cmd.get('cmd') == 'jack':
                    self.jack_cmd(cmd)
                elif cmd.get('cmd') == 'vdatrace':
                    self.vdatrace_cmd(cmd)
            except Exception as e:  # never let a bad command kill the bridge
                emit({'kind': 'ack', 'id': cmd.get('id'), 'ok': False, 'error': str(e)})
        if self.goal_waits:
            self.send_waiting_goals()
        t = time.monotonic()
        for b in list(self.batches):
            while b['i'] < len(b['msgs']) and t >= b['publish_at'] + b['i'] * PACE_S:
                m = b['msgs'][b['i']]
                b['pub'].publish(m)
                b['i'] += 1
                rid = m.request_id
                if rid in self.pending:
                    p = self.pending[rid]
                    p['attempts'] += 1
                    p['sent_at'] = t
                    if rid in self.tasks:
                        self.event(self.tasks[rid], 'submitted' if p['attempts'] == 1 else 'resent',
                                   'Sent to the RMF dispatcher on /task_api_requests' if p['attempts'] == 1 else
                                   f"No answer from the dispatcher - sent again (attempt {p['attempts']}, same request id)")
            if b['i'] >= len(b['msgs']) and t >= b['publish_at'] + len(b['msgs']) * PACE_S + PUBLISHER_LINGER_S:
                self.node.destroy_publisher(b['pub'])
                self.batches.remove(b)
        for pc in list(self.control_pubs):
            if t >= pc[1]:
                self.node.destroy_publisher(pc[0])
                self.control_pubs.remove(pc)
        # resend requests the dispatcher has not answered
        retry = []
        for rid, p in list(self.pending.items()):
            rec = self.tasks.get(rid)
            if rec is None or rec['response'] or rec['task_id']:
                del self.pending[rid]
            elif p['sent_at'] is not None and t - p['sent_at'] > RETRY_S:
                if p['attempts'] >= MAX_ATTEMPTS:
                    del self.pending[rid]
                    self.event(rec, 'lost', f"The dispatcher never answered after {MAX_ATTEMPTS} attempts - is it running?")
                else:
                    p['sent_at'] = None  # in a retry batch now; set again when it is published
                    retry.append(p['msg'])
        if retry:
            self.new_batch(retry, [])

    def new_batch(self, msgs, request_ids):
        pub = self.node.create_publisher(ApiRequest, '/task_api_requests', WMS_QOS)
        self.batches.append(dict(pub=pub, msgs=msgs, i=0, publish_at=time.monotonic() + DISCOVERY_WAIT_S))
        for m in msgs:
            if m.request_id in request_ids:  # task requests are tracked until the dispatcher answers
                self.pending.setdefault(m.request_id, dict(msg=m, attempts=0, sent_at=None))

    def submit(self, cmd):
        """cmd = {cmd: submit, id, origin: operator|demo, tasks: [{prefix, places}
                                                                 | {prefix, kind: delivery, places: [pickup, dropoff],
                                                                    payload: {sku, quantity}, handler}]}
        - one request per entry."""
        msgs, ids = [], []
        for entry in cmd['tasks']:
            places = [str(p) for p in entry['places']]
            prefix = re.sub(r'[^A-Za-z0-9]', '', str(entry.get('prefix', 'task'))) or 'task'
            msg = ApiRequest()
            msg.request_id = f"wms_{prefix}_" + str(uuid.uuid4())[:8]
            if entry.get('kind') == 'delivery':
                pl = entry.get('payload') or {}
                sku, qty, handler = str(pl.get('sku', 'pallet')), int(pl.get('quantity', 1)), str(entry.get('handler', ''))
                msg.json_msg = json.dumps(make_delivery(places[0], places[1], sku, qty, handler))
                category = 'delivery'
                text = f"pick-up {places[0]} → drop-off {places[1]} · payload {sku}" + (f" · handler {handler}" if handler else "")
            else:
                msg.json_msg = json.dumps(make_patrol(places))
                category = 'patrol'
                text = ' → '.join(places)
            msgs.append(msg)
            ids.append(msg.request_id)
            r = self.record(msg.request_id, request_id=msg.request_id, places=places, requester='wms',
                            category=category, origin=cmd.get('origin', 'operator'))
            self.event(r, 'generated', f"Task generated in the dashboard ({prefix}): {text}")
        self.new_batch(msgs, ids)
        emit({'kind': 'ack', 'id': cmd.get('id'), 'ok': True, 'request_ids': ids})
        self.flush(force=True)

    def cancel(self, cmd):
        msgs = []
        for task_id in cmd['task_ids']:
            msg = ApiRequest()
            msg.request_id = 'dashboard_cancel_' + str(uuid.uuid4())[:8]
            msg.json_msg = json.dumps({'type': 'cancel_task_request', 'task_id': task_id})
            msgs.append(msg)
            key = self.by_task_id.get(task_id)
            if key in self.tasks:
                self.event(self.tasks[key], 'cancel_requested', 'Cancel requested from the dashboard')
        if msgs:
            self.new_batch(msgs, [])
        emit({'kind': 'ack', 'id': cmd.get('id'), 'ok': True, 'count': len(msgs)})

    # ---- VDA 5050 mode: live conversion trace (developer view)
    def vdatrace_cmd(self, cmd):
        """on: subscribe /vda5050/trace (the VDA 5050 bridge then starts sampling: ~1 record per robot and topic per
        second, commands always); off: unsubscribe (the bridge stops building records). Nothing extra is asked of the
        robots - the bridge samples the messages it converts anyway."""
        on = bool(cmd.get('on'))
        if on and self.trace_sub is None:
            self.trace_sub = self.node.create_subscription(String, '/vda5050/trace', self.on_trace, 50)
        elif not on and self.trace_sub is not None:
            self.node.destroy_subscription(self.trace_sub)
            self.trace_sub = None
        emit({'kind': 'ack', 'id': cmd.get('id'), 'ok': True, 'text': f"VDA 5050 trace {'on' if on else 'off'}"})

    def on_trace(self, m):
        try:
            rec = json.loads(m.data)
        except ValueError:
            return
        emit({'kind': 'vdatrace', 'rec': rec})

    # ---- manual control (RViz-style): pose estimate, Nav2 goal, cancel - for debugging / lost localization
    def manual(self, cmd):
        robot = cmd['robot']
        if robot not in ROBOTS:
            raise ValueError(f'unknown robot {robot}')
        stamp = self.node.get_clock().now().to_msg()
        if cmd['cmd'] in ('initialpose', 'goal'):
            x, y, yaw = float(cmd['x']), float(cmd['y']), float(cmd['yaw'])
            q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        if cmd['cmd'] == 'initialpose':
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id, msg.header.stamp = 'map', stamp
            p = msg.pose.pose
            p.position.x, p.position.y = x, y
            p.orientation.z, p.orientation.w = q[2], q[3]
            cov = [0.0] * 36
            cov[0] = cov[7] = 0.25    # sigma 0.5 m, like RViz "2D Pose Estimate"
            cov[35] = 0.06853891945   # sigma ~15 deg
            msg.pose.covariance = cov
            self.pub(f'/{robot}/initialpose', PoseWithCovarianceStamped).publish(msg)
            text = f'initial pose sent: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)'
        elif cmd['cmd'] == 'goal':
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id, goal.pose.header.stamp = 'map', stamp
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = q[2], q[3]
            if robot not in self.nav_clients:
                self.nav_clients[robot] = ActionClient(self.node, NavigateToPose, f'/{robot}/navigate_to_pose')
            self.goal_waits.append({'robot': robot, 'goal': goal, 'id': cmd.get('id'), 'until': time.monotonic() + GOAL_WAIT_S,
                                    'text': f'({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)'})
            self.send_waiting_goals()
            return  # acknowledged when Nav2 accepts / rejects it (send_waiting_goals)
        else:
            client = self.cancel_clients.get(robot)
            if client is None:
                client = self.cancel_clients[robot] = self.node.create_client(CancelGoal, f'/{robot}/navigate_to_pose/_action/cancel_goal')
            if not client.service_is_ready():
                raise RuntimeError(f'{robot}: Nav2 navigate_to_pose is not available (stack down?)')
            client.call_async(CancelGoal.Request())  # zero goal id + zero stamp = cancel all goals
            text = 'cancel of all Nav2 goals sent'
        emit({'kind': 'ack', 'id': cmd.get('id'), 'ok': True, 'text': f'{robot}: {text}'})

    def send_waiting_goals(self):
        now = time.monotonic()
        for w in list(self.goal_waits):
            client = self.nav_clients[w['robot']]
            if client.server_is_ready():
                self.goal_waits.remove(w)
                fut = client.send_goal_async(w['goal'])
                fut.add_done_callback(lambda f, w=w: self.goal_answer(f, w))
            elif now > w['until']:
                self.goal_waits.remove(w)
                emit({'kind': 'ack', 'id': w['id'], 'ok': False,
                      'error': f"{w['robot']}: Nav2 navigate_to_pose is not available (stack down or not reachable)"})

    def goal_answer(self, fut, w):
        try:
            handle = fut.result()
        except Exception as e:
            emit({'kind': 'ack', 'id': w['id'], 'ok': False, 'error': f"{w['robot']}: Nav2 goal failed: {e}"})
            return
        if handle is not None and handle.accepted:
            emit({'kind': 'ack', 'id': w['id'], 'ok': True, 'text': f"{w['robot']}: Nav2 goal accepted {w['text']}"})
        else:
            emit({'kind': 'ack', 'id': w['id'], 'ok': False, 'error': f"{w['robot']}: Nav2 rejected the goal {w['text']}"})

    # ---- payload jack (limo2): manual jog / re-zero + full sequences, via ~/esp32_jack/jack_server.py
    def jack_cmd(self, cmd):
        """jog_up / jog_down: one keep-alive (the browser repeats it while the button is held; the jack server
        stops the motor 0.4 s after the last one). jog_stop. up / down: full sequence (std_srvs/Trigger).
        mark_down / mark_up: a person confirms the jack is fully down / up -> saved state 0 / 1."""
        robot, action = cmd.get('robot'), cmd.get('action')
        if robot not in JACK_ROBOTS:
            raise ValueError(f'{robot} has no jack')
        if action not in JACK_ACTIONS:
            raise ValueError(f'unknown jack action {action}')
        if action.startswith('jog_'):
            self.pub(f'/{robot}/jack_jog', String).publish(String(data=action[4:]))
            emit({'kind': 'ack', 'id': cmd.get('id'), 'ok': True, 'text': f'{robot}: jog {action[4:]}'})
            return
        srv = {'up': 'jack_up', 'down': 'jack_down', 'mark_down': 'jack_mark_down', 'mark_up': 'jack_mark_up',
               'home': 'jack_home'}[action]
        key = f'/{robot}/{srv}'
        client = self.jack_clients.get(key)
        if client is None:
            client = self.jack_clients[key] = self.node.create_client(Trigger, key)
        if not client.service_is_ready():
            raise RuntimeError(f'{key} not available - is the jack server running on {robot}?')

        def done(fut, cid=cmd.get('id')):
            try:
                r = fut.result()
                emit({'kind': 'ack', 'id': cid, 'ok': bool(r.success), 'text': f'{robot}: {r.message}',
                      **({} if r.success else {'error': f'{robot}: {r.message}'})})
            except Exception as e:  # noqa: BLE001
                emit({'kind': 'ack', 'id': cid, 'ok': False, 'error': f'{key} failed: {e}'})
        client.call_async(Trigger.Request()).add_done_callback(done)

    # ---- software E-STOP / release (RMF interrupt + commission, Nav2 cancel)
    def control_publish(self, payloads):
        """Publish now (no discovery wait): both sides are transient-local, so the fleet adapters receive these as
        soon as they match. Closed after 10 s so nothing is replayed to a restarted RMF later."""
        pub = self.node.create_publisher(ApiRequest, '/task_api_requests', WMS_QOS)
        ids = []
        for kind, robot, payload in payloads:
            m = ApiRequest()
            m.request_id = f'dashboard_{kind}_' + str(uuid.uuid4())[:8]
            m.json_msg = json.dumps(payload)
            self.control_reqs[m.request_id] = (kind, robot)
            pub.publish(m)
            ids.append(m.request_id)
        self.control_pubs.append((pub, time.monotonic() + 10.0))
        return ids

    def robot_fleet(self, robot):
        for fleet, v in self.fleets.items():
            if robot in v.get('robots', {}) and now_ms() - self.heartbeat.get(fleet, 0) < 5000:
                return fleet, v['robots'][robot]
        return None, None

    def nav2_cancel(self, robot):
        client = self.cancel_clients.get(robot)
        if client is None:
            client = self.cancel_clients[robot] = self.node.create_client(CancelGoal, f'/{robot}/navigate_to_pose/_action/cancel_goal')
        if client.service_is_ready():
            client.call_async(CancelGoal.Request())
            return True
        return False

    def estop_load(self):
        try:
            data = json.loads(self.estop_file.read_text())
            self.estopped = {r: dict(fleet=e.get('fleet'), task_id=e.get('task_id'), token=e.get('token'), at=e.get('at', now_ms()))
                             for r, e in data.items() if r in ROBOTS}
        except (OSError, ValueError, AttributeError):
            self.estopped = {}

    def estop_save(self):
        try:
            self.estop_file.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.estop_file.with_suffix('.tmp')
            tmp.write_text(json.dumps(self.estopped, indent=1))
            tmp.replace(self.estop_file)
        except OSError as e:
            self.estop_errors.append(f'could not save E-STOP state: {e}')

    def prune_replayed(self):
        """Once, 10 s after start: the latched /task_api_requests and /task_state_update replay OLD tasks (often in an
        old, non-final state) to a restarted bridge. Drop every record known only from that replay - no fresh task
        state since start and not the task a robot is running now - so old tasks do not show as active again."""
        if self.replay_pruned or now_ms() - self.started < 10_000:
            return
        self.replay_pruned = True
        running = {st.get('task_id') for v in self.fleets.values() for st in (v.get('robots') or {}).values() if isinstance(st, dict)}
        cut = self.started + 3000
        for key, r in list(self.tasks.items()):
            if r['created'] < cut and r.get('state_at', 0) < cut and r.get('task_id') not in running:
                self.tasks.pop(key)
                if r.get('task_id'):
                    self.by_task_id.pop(r['task_id'], None)
        self.dirty = True

    def estop_tick(self):
        """Every E-STOPPED robot keeps RMF commission off: re-sent every 15 s while its fleet adapter is up (a restarted
        adapter starts commissioned), and once after a bridge restart also cancels its Nav2 goals."""
        self.prune_replayed()
        payloads, t = [], time.monotonic()
        for r, e in self.estopped.items():
            fleet, _ = self.robot_fleet(r)
            if not fleet or t - self.estop_asserted.get(r, -1e9) < 15.0:
                continue
            if r not in self.estop_asserted:
                self.nav2_cancel(r)
            self.estop_asserted[r] = t
            e['fleet'] = fleet
            payloads.append(('commission', r, {'type': 'robot_commission_request', 'robot': r, 'fleet': fleet,
                                               'commission': {'dispatch_tasks': False, 'direct_tasks': False, 'idle_behavior': False},
                                               'pending_dispatch_tasks_policy': 'complete'}))
        if payloads:
            self.control_publish(payloads)

    def task_closed(self, task_id):
        """True when the dashboard saw this task cancelled (or asked to cancel it), completed or failed."""
        r = self.tasks.get(self.by_task_id.get(task_id))
        return bool(r) and any(k in r['times'] for k in ('cancel_requested', 'canceled', 'completed', 'failed'))

    def estop_cmd(self, cmd):
        robots = [r for r in cmd.get('robots') or ROBOTS if r in ROBOTS]
        payloads, report = [], []
        for r in robots:
            fleet, state = self.robot_fleet(r)
            if cmd['cmd'] == 'estop':
                task_id = (state or {}).get('task_id') or None
                if fleet:
                    # 1) no new tasks, no idle behaviour (it would drive home); queued tasks are kept for later
                    payloads.append(('commission', r, {'type': 'robot_commission_request', 'robot': r, 'fleet': fleet,
                                                       'commission': {'dispatch_tasks': False, 'direct_tasks': False, 'idle_behavior': False},
                                                       'pending_dispatch_tasks_policy': 'complete'}))
                    # 2) pause the task it is executing: RMF stops the robot and holds it (resume needs the token)
                    if task_id:
                        payloads.append(('interrupt', r, {'type': 'interrupt_task_request', 'task_id': task_id, 'labels': ['dashboard E-STOP']}))
                # 3) and cancel its Nav2 goals directly (manual goals, robots not in RMF)
                nav = self.nav2_cancel(r)
                if fleet or nav:
                    self.estopped[r] = dict(fleet=fleet, task_id=task_id, token=None, at=now_ms())
                    self.estop_asserted[r] = time.monotonic()
                    report.append(f"{r}: {'task ' + task_id + ' interrupted, ' if task_id else ''}{'RMF commission off, ' if fleet else ''}{'Nav2 goals cancelled' if nav else 'Nav2 not reachable'}")
                else:
                    report.append(f'{r}: not running')
            else:
                e = self.estopped.pop(r, None)
                self.estop_asserted.pop(r, None)
                if e is None:
                    continue
                # 2026-11-28: never resume a task that was cancelled meanwhile (a release used to resume it, and the
                # robot drove on to a cancelled destination); cancel it once more instead so it cannot come back.
                closed = bool(e['task_id']) and self.task_closed(e['task_id'])
                if e['task_id'] and closed:
                    payloads.append(('cancel', r, {'type': 'cancel_task_request', 'task_id': e['task_id']}))
                elif e['task_id'] and e['token']:
                    payloads.append(('resume', r, {'type': 'resume_task_request', 'for_task': e['task_id'], 'for_tokens': [e['token']], 'labels': ['dashboard E-STOP released']}))
                if e['fleet']:
                    payloads.append(('commission', r, {'type': 'robot_commission_request', 'robot': r, 'fleet': e['fleet'],
                                                       'commission': {'dispatch_tasks': True, 'direct_tasks': True, 'idle_behavior': True}}))
                report.append(f"{r}: released" + (f" (task {e['task_id']} was cancelled - not resumed)" if closed else
                                                  f" (task {e['task_id']} resumed)" if e['task_id'] and e['token'] else ''))
        if payloads:
            self.control_publish(payloads)
        self.estop_save()
        self.dirty = True
        emit({'kind': 'ack', 'id': cmd.get('id'), 'ok': True, 'text': '; '.join(report) or 'nothing to do'})

    def pub(self, topic, kind):
        if topic not in self.manual_pubs:
            self.manual_pubs[topic] = self.node.create_publisher(kind, topic, 10)
        return self.manual_pubs[topic]

    # ---- output
    def flush(self, force=False):
        t = time.monotonic()
        if not (force or self.dirty or t - self.last_flush > 5.0):
            return
        self.dirty = False
        self.last_flush = t
        ms = now_ms()
        emit({'kind': 'rmf', 't': ms,
              'fleets': {k: dict(v, alive=(ms - self.heartbeat.get(k, 0)) < 3000) for k, v in self.fleets.items()},
              'heartbeat': {k: ms - v for k, v in self.heartbeat.items()},
              'plans': self.plans,
              'estop': {r: dict(task_id=e['task_id'], interrupted=bool(e['token']), at=e['at']) for r, e in self.estopped.items()},
              'estop_errors': self.estop_errors,
              'tasks': sorted(self.tasks.values(), key=lambda r: r['created'])})


def main():
    rclpy.init()
    node = Telemetry()
    RmfFlow(node)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
