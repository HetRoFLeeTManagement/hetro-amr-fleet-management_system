"""Live conversion trace for the dashboard's developer view: what each MQTT (VDA 5050 JSON) message became on
ROS (listener, direction "in") and which ROS input made each MQTT message (talker, direction "out").

Topic /vda5050/trace (std_msgs/String, JSON). Costs nothing while nobody subscribes: records are only built when
the topic has a subscriber, and per (robot, kind) at most one record per `min_period_s` - except commands
(order, instantActions, connection), which are always recorded because they are rare and matter.
No extra data is requested from the robots: it samples messages the laptop receives / sends anyway.

Record:
  {"dir": "in"|"out", "t": unix_s, "robot": "limo1" | null, "key": "limo1/visualization",
   "mqtt": {"topic": "uagv/v2/AgileX/limo1/visualization", "json": {...}},
   "ros":  [{"topic": "/tf", "type": "tf2_msgs/msg/TFMessage", "msg": {...}}, ...]}
"""

import json
import threading
import time

from std_msgs.msg import String

TRACE_TOPIC = '/vda5050/trace'
ALWAYS = ('order', 'instantActions', 'connection')
MAX_JSON_CHARS = 6000          # a state message with long action lists is cut here (display only)


def ros_to_dict(msg):
    """ROS message -> plain dict (for display); never raises."""
    try:
        from rosidl_runtime_py.convert import message_to_ordereddict
        return json.loads(json.dumps(message_to_ordereddict(msg), default=str))
    except Exception:          # noqa: BLE001
        return {'repr': str(msg)[:500]}


def ros_type(msg):
    mod = type(msg).__module__.split('.')
    return f'{mod[0]}/{mod[1]}/{type(msg).__name__}' if len(mod) >= 2 else type(msg).__name__


def _cut(obj):
    text = json.dumps(obj, separators=(',', ':'), default=str)
    return obj if len(text) <= MAX_JSON_CHARS else {'_truncated': True, 'text': text[:MAX_JSON_CHARS]}


class Tracer:
    def __init__(self, node, min_period_s=1.0):
        self.pub = node.create_publisher(String, TRACE_TOPIC, 10)
        self.min_period_s = min_period_s
        self._last = {}
        self._lock = threading.Lock()

    def active(self):
        try:
            return self.pub.get_subscription_count() > 0
        except Exception:      # noqa: BLE001 - node shutting down
            return False

    def due(self, key, kind):
        """True if a record for this key should be built now."""
        if not self.active():
            return False
        if kind in ALWAYS:
            return True
        now = time.monotonic()
        with self._lock:
            if now - self._last.get(key, 0.0) < self.min_period_s:
                return False
            self._last[key] = now
        return True

    def emit(self, direction, robot, kind, mqtt_topic, mqtt_json, ros):
        rec = {'dir': direction, 't': round(time.time(), 3), 'robot': robot, 'key': f'{robot or "fleet"}/{kind}',
               'mqtt': {'topic': mqtt_topic, 'json': _cut(mqtt_json)}, 'ros': ros}
        try:
            self.pub.publish(String(data=json.dumps(rec, separators=(',', ':'), default=str)))
        except Exception:      # noqa: BLE001 - display only, never disturb the bridge
            pass


def ros_entry(topic, msg):
    return {'topic': topic, 'type': ros_type(msg), 'msg': ros_to_dict(msg)}
