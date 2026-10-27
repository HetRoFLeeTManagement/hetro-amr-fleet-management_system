"""VDA 5050 protocol constants, MQTT topic names and the message header.

Pure Python (no ROS) so it can be unit-tested and reused by the robot side.
Reference: VDA 5050 v2.0.0 (spec/VDA5050, branch release/2.0.0), sections 6.2-6.5.
"""

import re
import threading
from datetime import datetime, timezone

VDA_VERSION = '2.0.0'          # protocol version written into every header
INTERFACE_NAME = 'uagv'        # 1st MQTT topic level (spec 6.3, suggested for a local broker)
MAJOR_VERSION = 'v2'           # 2nd MQTT topic level

# Subtopics (spec 6.5)
ORDER = 'order'                        # master -> AGV
INSTANT_ACTIONS = 'instantActions'     # master -> AGV
STATE = 'state'                        # AGV -> master
VISUALIZATION = 'visualization'        # AGV -> master
CONNECTION = 'connection'              # AGV -> master (QoS 1, retained, Last Will)
FACTSHEET = 'factsheet'                # AGV -> master
SUBTOPICS = (ORDER, INSTANT_ACTIONS, STATE, VISUALIZATION, CONNECTION, FACTSHEET)

# MQTT QoS per subtopic (spec 6.2: 0 for everything except connection = 1)
QOS = {ORDER: 0, INSTANT_ACTIONS: 0, STATE: 0, VISUALIZATION: 0, FACTSHEET: 0, CONNECTION: 1}

# Fleet extensions, deliberately OUTSIDE the uagv/ namespace so VDA 5050 tools ignore them.
HEARTBEAT_PREFIX = 'fms/v1/heartbeat'          # + /<fleet>  (laptop -> robots, 2 Hz)
MASTER_CONNECTION_TOPIC = 'fms/v1/master/connection'   # retained ONLINE / Last Will CONNECTIONBROKEN

# spec 6.3: manufacturer / serialNumber must not contain '/' (topic separator) or '$' (broker internal)
_SERIAL_RE = re.compile(r'^[A-Za-z0-9_.:\-]+$')


def check_name(value: str, what: str) -> str:
    if not value or not _SERIAL_RE.match(value):
        raise ValueError(f'{what} {value!r} may only contain A-Z a-z 0-9 _ . : -')
    return value


def vda_topic(manufacturer: str, serial_number: str, subtopic: str,
              interface_name: str = INTERFACE_NAME, major_version: str = MAJOR_VERSION) -> str:
    """uagv/v2/<manufacturer>/<serialNumber>/<subtopic>   (spec 6.3)."""
    if subtopic not in SUBTOPICS:
        raise ValueError(f'unknown VDA 5050 subtopic {subtopic!r}')
    check_name(manufacturer, 'manufacturer')
    check_name(serial_number, 'serialNumber')
    return f'{interface_name}/{major_version}/{manufacturer}/{serial_number}/{subtopic}'


def heartbeat_topic(fleet: str) -> str:
    return f'{HEARTBEAT_PREFIX}/{check_name(fleet, "fleet")}'


def iso_timestamp(t: datetime = None) -> str:
    """ISO 8601 UTC with milliseconds, e.g. 2026-10-12T09:15:03.120Z (spec 6.4)."""
    t = t or datetime.now(timezone.utc)
    return t.astimezone(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.') + f'{t.microsecond // 1000:03d}Z'


def parse_timestamp(text: str) -> datetime:
    """Inverse of iso_timestamp; accepts any fraction length and 'Z' or an offset."""
    s = text.strip().replace('Z', '+00:00')
    m = re.match(r'^(.*T\d\d:\d\d:\d\d)(\.\d+)?(.*)$', s)
    if m and m.group(2):            # python 3.10 fromisoformat wants 3 or 6 fraction digits
        frac = (m.group(2)[1:] + '000000')[:6]
        s = f'{m.group(1)}.{frac}{m.group(3)}'
    return datetime.fromisoformat(s)


class HeaderFactory:
    """Protocol header for one AGV (spec 6.4). headerId is counted per subtopic and increases by
    one with every message sent on that subtopic. Thread safe."""

    def __init__(self, manufacturer: str, serial_number: str, version: str = VDA_VERSION):
        self.manufacturer = check_name(manufacturer, 'manufacturer')
        self.serial_number = check_name(serial_number, 'serialNumber')
        self.version = version
        self._ids = {}
        self._lock = threading.Lock()

    def make(self, subtopic: str) -> dict:
        with self._lock:
            hid = self._ids.get(subtopic, -1) + 1
            self._ids[subtopic] = hid
        return {
            'headerId': hid,
            'timestamp': iso_timestamp(),
            'version': self.version,
            'manufacturer': self.manufacturer,
            'serialNumber': self.serial_number,
        }
