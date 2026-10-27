"""Listener decoding: acceptance rules (VDA 5050 2.0.0) and conversions for RMF."""

import copy

import pytest

from fleet_vda5050_bridge import config as config_mod
from fleet_vda5050_bridge.vda5050 import decode
from fleet_vda5050_bridge.vda5050 import protocol as p


def state(**kw):
    """A minimal state message that is valid against the official 2.0.0 schema."""
    s = {'headerId': 1, 'timestamp': p.iso_timestamp(), 'version': '2.0.0', 'manufacturer': 'AgileX',
         'serialNumber': 'limo2', 'orderId': '', 'orderUpdateId': 0, 'lastNodeId': '', 'lastNodeSequenceId': 0,
         'nodeStates': [], 'edgeStates': [], 'driving': False, 'actionStates': [],
         'batteryState': {'batteryCharge': 50.0, 'charging': False}, 'operatingMode': 'AUTOMATIC',
         'errors': [], 'safetyState': {'eStop': 'NONE', 'fieldViolation': False},
         'agvPosition': {'x': 1.0, 'y': 2.0, 'theta': 3.0, 'mapId': 'L1', 'positionInitialized': True,
                         'localizationScore': 0.9}}
    s.update(kw)
    return s


@pytest.fixture(scope='module')
def limo2():
    return config_mod.load().robots['limo2']


def test_valid_state_accepted():
    decode.check(p.STATE, state(), 'AgileX', 'limo2')


@pytest.mark.parametrize('mutate, why', [
    (lambda s: s.pop('batteryState'), 'schema'),
    (lambda s: s.update(driving='yes'), 'schema'),
    (lambda s: s['agvPosition'].pop('positionInitialized'), 'schema'),
    (lambda s: s.update(serialNumber='limo1'), 'identity'),
    (lambda s: s.update(manufacturer='Hiwonder'), 'identity'),
    (lambda s: s.update(version='1.1.0'), 'version'),
])
def test_bad_state_rejected(mutate, why):
    s = state()
    mutate(s)
    with pytest.raises(decode.Rejected, match=why if why != 'identity' else 'identity'):
        decode.check(p.STATE, s, 'AgileX', 'limo2')


def test_non_json_rejected():
    with pytest.raises(decode.Rejected):
        decode.check(p.STATE, None, 'AgileX', 'limo2')


def test_non_strict_skips_only_schema():
    s = state()
    s.pop('batteryState')
    decode.check(p.STATE, s, 'AgileX', 'limo2', strict=False)
    s['serialNumber'] = 'x'
    with pytest.raises(decode.Rejected):
        decode.check(p.STATE, s, 'AgileX', 'limo2', strict=False)


def test_header_tracker():
    h = decode.HeaderTracker()
    assert h.accept(p.STATE, 5) and h.accept(p.STATE, 6)
    assert not h.accept(p.STATE, 6)                 # duplicate
    assert not h.accept(p.STATE, 4)                 # out of order
    assert h.accept(p.STATE, 9) and h.gaps == 2     # 7, 8 lost (QoS 0)
    assert h.accept(p.VISUALIZATION, 0)             # counted per subtopic
    assert h.accept(p.STATE, 0)                     # 0 = robot restarted its counters
    assert h.accept(p.STATE, 1) and not h.accept(p.STATE, 1)
    h.accept(p.STATE, 500)
    assert h.accept(p.STATE, 3)                     # big drop back = restart (first message lost)
    h.reset()
    assert h.accept(p.STATE, 2)                     # after connection ONLINE anything goes


def test_pose_and_covariance_gate():
    x, y, th, m, init, score = decode.pose(state())
    assert (x, y, th, m, init, score) == (1.0, 2.0, 3.0, 'L1', True, 0.9)
    assert decode.covariance0(True, 0.9) == pytest.approx(0.1)
    # RMF COV_GATE: cov[0] > 0.5 withholds the robot  <=>  localizationScore < 0.5
    assert decode.covariance0(True, 0.49) > 0.5 and decode.covariance0(True, 0.51) < 0.5
    assert decode.covariance0(False, 0.99) == 1.0                  # not localized -> never trusted
    assert decode.covariance0(True, None, 0.05) == 0.05            # optional score missing


def test_battery_volts(limo2):
    s = state(batteryState={'batteryCharge': 50.0, 'batteryVoltage': 11.82, 'charging': False})
    assert decode.battery_volts(s, limo2.battery) == 11.82          # voltage wins when present
    s = state(batteryState={'batteryCharge': 50.0, 'charging': False})
    v = decode.battery_volts(s, limo2.battery)
    assert v == pytest.approx(11.25)                                # 9.9 + 0.5 * (12.6 - 9.9)
    # the RMF adapter's own formula gives the robot's percentage back
    assert (v - 9.9) / (12.6 - 9.9) == pytest.approx(0.5)


def test_jack_state():
    assert decode.jack_state(state(loads=[])) == '0'
    assert decode.jack_state(state(loads=[{'loadType': 'pallet'}])) == '1'
    assert decode.jack_state(state()) is None                       # loads omitted = unknown (spec)
    info = [{'infoType': 'jackState', 'infoLevel': 'INFO', 'infoDescription': 'MOVING_UP'}]
    assert decode.jack_state(state(loads=[], information=info)) == 'MOVING_UP'
    assert decode.jack_state(state(loads=[], informations=info)) == 'MOVING_UP'   # InOrbit field name


def test_velocity_and_summary():
    s = state(velocity={'vx': 0.2, 'vy': 0.0, 'omega': 0.1},
              errors=[{'errorType': 'noRouteError', 'errorLevel': 'FATAL', 'errorDescription': 'x'}])
    assert decode.velocity(s) == (0.2, 0.0, 0.1)
    sm = decode.summary(s)
    assert sm['errors'][0]['type'] == 'noRouteError' and sm['batteryCharge'] == 50.0


def test_mock_agv_messages_are_valid():
    """The fake robots used in the e2e tests must themselves follow the standard."""
    from types import SimpleNamespace
    from fleet_vda5050_bridge.tools.mock_agv import FakeAgv
    from fleet_vda5050_bridge.vda5050 import schema
    cfg = config_mod.load()
    args = SimpleNamespace(start_charge=80.0, score=0.97, charge_only=False, inject_bad=False, quiet=True,
                           speed=1.0, speed_scale=4.0, action_time=0.8, unreachable_x=50.0, ignore_x=-99.0)
    agv = FakeAgv(cfg.robots['limo2'], cfg, args)
    sent = []
    agv.mqtt.publish_json = lambda topic, obj, *a, **k: sent.append((topic, copy.deepcopy(obj)))
    agv.publish_state()
    agv.publish_vis()
    for topic, obj in sent:
        assert schema.errors(topic.rsplit('/', 1)[1], obj) == []
    st = sent[0][1]
    assert st['batteryState']['batteryVoltage'] == pytest.approx(9.9 + 0.8 * 2.7, abs=1e-3)
    assert decode.jack_state(st) == '0'


def test_connection_of_a_restarted_agv_is_never_a_duplicate():
    from fleet_vda5050_bridge.vda5050.decode import HeaderTracker
    h = HeaderTracker()
    assert h.accept('connection', 1)          # ONLINE
    assert h.accept('connection', 2)          # OFFLINE (clean stop)
    assert h.accept('connection', 1)          # restarted: ONLINE again, headerId 1
    assert h.accept('state', 5) and not h.accept('state', 5)   # other topics keep the duplicate check
