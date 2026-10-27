"""Decode messages the AGVs send (state, visualization, connection) - VDA 5050 v2.0.0 - into the plain
values the RMF fleet adapters and the dashboard use. Pure Python, no ROS.

Acceptance rules (a message failing one is DROPPED and counted, never half-used):
  1. valid JSON object, valid against the official 2.0.0 JSON schema of its subtopic (strict mode)
  2. header manufacturer / serialNumber equal to the ones in the MQTT topic (spec 6.3 / 6.4)
  3. header version major == 2 (spec 6.4: major version must match the topic's 'v2')
  4. headerId not a duplicate / not older than the last one on that subtopic (spec 6.4: +1 per message);
     a big jump back is accepted as a robot restart (its counters start again at 0)

Conversions (TOPICS_AND_DATA_MAPPING.md section 7):
  pose          agvPosition {x, y, theta, mapId}            -> (x, y, yaw) in map
  localization  agvPosition.localizationScore (0..1, 1=good) -> AMCL cov[0] = 1 - score  (RMF gate cov[0] > 0.5
                                                                 <=> score < 0.5); positionInitialized false -> 1.0
  battery       batteryState.batteryVoltage [V] if present, else batteryCharge [%] -> V with the robot's range
  velocity      velocity {vx, vy, omega} (vehicle frame)
  jack          information[] infoType 'jackState' (exact string) else loads ([] -> '0', non-empty -> '1')
Only standard fields are used for RMF logic; information[] (spec: "visualization or debugging only") is used
only for the exact jack string and display values.
"""

from . import protocol as p
from . import schema

INFO_KEYS = ('information', 'informations')        # spec 2.0 name / name used by the InOrbit connector


class Rejected(Exception):
    """Message not accepted; str(e) says why."""


# ---------------------------------------------------------------- acceptance
def check(subtopic: str, msg, manufacturer: str, serial_number: str, strict: bool = True):
    """Raise Rejected if the message must not be used."""
    if not isinstance(msg, dict):
        raise Rejected('payload is not a JSON object')
    if strict:
        errs = schema.errors(subtopic, msg)
        if errs:
            raise Rejected('schema: ' + ' | '.join(errs[:3]))
    if msg.get('manufacturer') not in (None, manufacturer) or msg.get('serialNumber') not in (None, serial_number):
        raise Rejected(f"header identity {msg.get('manufacturer')}/{msg.get('serialNumber')} does not match "
                       f'topic {manufacturer}/{serial_number}')
    version = str(msg.get('version', ''))
    if version and version.split('.')[0] != p.MAJOR_VERSION.lstrip('v'):
        raise Rejected(f'protocol version {version} is not {p.MAJOR_VERSION}.x')


class HeaderTracker:
    """headerId order per subtopic of one AGV (spec 6.4: increases by 1 per sent message).
    A restarted AGV counts from 0 again: headerId 0 is always accepted, a drop back by more than
    RESTART_GAP too, and reset() (called on connection ONLINE, spec 6.14) forgets everything."""
    RESTART_GAP = 10

    def __init__(self):
        self.last = {}
        self.gaps = 0          # messages the AGV sent that we never received (QoS 0 losses)

    def reset(self):
        self.last.clear()

    def accept(self, subtopic: str, header_id) -> bool:
        if not isinstance(header_id, int):
            return True
        if subtopic == 'connection':
            # Always taken: rare, retained, and itself the restart signal. A restarted AGV's "ONLINE" (headerId 1)
            # came after its old "OFFLINE" (headerId 2) and was dropped as a duplicate - the robot then stayed
            # OFFLINE in /vda5050/robot_states although its data flowed (live, 2026-10-14).
            return True
        prev = self.last.get(subtopic)
        if prev is not None and header_id != 0:
            if header_id == prev or prev - self.RESTART_GAP <= header_id < prev:
                return False                                   # duplicate / out of order
            if header_id > prev + 1:
                self.gaps += header_id - prev - 1
        self.last[subtopic] = header_id
        return True


# ---------------------------------------------------------------- conversions
def pose(msg: dict):
    """(x, y, theta, mapId, positionInitialized, localizationScore or None) or None."""
    ap = msg.get('agvPosition')
    if not isinstance(ap, dict):
        return None
    return (float(ap['x']), float(ap['y']), float(ap['theta']), ap['mapId'],
            bool(ap['positionInitialized']),
            None if ap.get('localizationScore') is None else float(ap['localizationScore']))


def covariance0(position_initialized: bool, score, missing_score_cov: float = 0.05) -> float:
    """AMCL-style cov[0] for the RMF adapters' COV_GATE (0.5) from the VDA localization fields."""
    if not position_initialized:
        return 1.0
    if score is None:
        return float(missing_score_cov)
    return 1.0 - max(0.0, min(1.0, score))


def battery_volts(msg: dict, battery_cfg):
    """Volts for the adapter's battery topic, or None. Uses batteryVoltage if given (> 0), otherwise turns
    the required batteryCharge [%] back into volts with the robot's SoC range."""
    bs = msg.get('batteryState')
    if not isinstance(bs, dict):
        return None
    v = bs.get('batteryVoltage')
    if isinstance(v, (int, float)) and v > 0:
        return float(v)
    c = bs.get('batteryCharge')
    if isinstance(c, (int, float)) and battery_cfg is not None:
        return battery_cfg.volts_from_charge(float(c))
    return None


def battery_percent(msg: dict):
    bs = msg.get('batteryState')
    return float(bs['batteryCharge']) if isinstance(bs, dict) and 'batteryCharge' in bs else None


def velocity(msg: dict):
    v = msg.get('velocity')
    if not isinstance(v, dict):
        return None
    return float(v.get('vx', 0.0)), float(v.get('vy', 0.0)), float(v.get('omega', 0.0))


def information(msg: dict):
    for k in INFO_KEYS:
        if isinstance(msg.get(k), list):
            return msg[k]
    return []


def info_entry(msg: dict, info_type: str):
    for i in information(msg):
        if isinstance(i, dict) and i.get('infoType') == info_type:
            return i
    return None


def info_reference(entry, key, default=None):
    for r in (entry or {}).get('infoReferences') or []:
        if r.get('referenceKey') == key:
            return r.get('referenceValue')
    return default


def jack_state(msg: dict):
    """'0' / '1' / 'MOVING_UP' / ... like /limo2/jack_state, or None if the AGV reports nothing about it."""
    e = info_entry(msg, 'jackState')
    if e is not None and e.get('infoDescription'):
        return str(e['infoDescription'])
    loads = msg.get('loads')
    if isinstance(loads, list):
        return '1' if loads else '0'
    return None


def summary(msg: dict) -> dict:
    """Compact robot status for /vda5050/robot_states (dashboard / debugging)."""
    return {
        'orderId': msg.get('orderId'), 'lastNodeId': msg.get('lastNodeId'), 'driving': msg.get('driving'),
        'paused': msg.get('paused'), 'operatingMode': msg.get('operatingMode'),
        'batteryCharge': battery_percent(msg),
        'errors': [{'type': e.get('errorType'), 'level': e.get('errorLevel'), 'description': e.get('errorDescription')}
                   for e in msg.get('errors') or []],
        'actions': [{'id': a.get('actionId'), 'type': a.get('actionType'), 'status': a.get('actionStatus')}
                    for a in msg.get('actionStates') or []],
        'loads': msg.get('loads'),
        'safety': msg.get('safetyState'),
    }
