"""Robot-side VDA 5050 logic with a fake robot (no ROS, no broker). Every published message is checked against the
official 2.0.0 schemas (via the laptop package's validator)."""

import filecmp
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
LAPTOP = os.path.join(PKG, '..', '..', 'laptop_side', 'fleet_vda5050_bridge')
sys.path.insert(0, LAPTOP)

from fleet_vda5050_robot import config as config_mod          # noqa: E402
from fleet_vda5050_robot.agv import Agv                        # noqa: E402
from fleet_vda5050_bridge.vda5050 import messages as m         # noqa: E402  (laptop encoders = the real sender)
from fleet_vda5050_bridge.vda5050 import protocol as lp        # noqa: E402
from fleet_vda5050_bridge.vda5050 import schema                # noqa: E402


class Log:
    def info(self, *_):
        pass
    warning = error = info


class FakeIO:
    def __init__(self, jack='0'):
        self.p = (0.0, 2.9, math.pi, True)
        self.nav_calls, self.nav_cb, self.cancelled, self.jack_calls, self.jack_cb = [], None, 0, [], None
        self.inits, self.js = [], jack
        self.on_stopped = []           # Nav2 has not ended the cancelled goal yet (like the real bt_navigator)

    def nav2_goal_ended(self):
        waiting, self.on_stopped = self.on_stopped, []
        for fn in waiting:
            fn()

    def navigate(self, x, y, th, cb):
        self.nav_calls.append((x, y, th))
        self.nav_cb = cb

    def cancel_navigation(self, on_stopped=None):
        self.cancelled += 1
        if on_stopped is not None:
            self.on_stopped.append(on_stopped)

    def jack(self, t, cb):
        self.jack_calls.append(t)
        self.jack_cb = cb

    def init_pose(self, x, y, th):
        self.inits.append((x, y, th))

    def pose(self):
        return self.p

    def localization_score(self):
        return 0.97

    def amcl_cov(self):
        return (0.03, 0.03, 0.01)

    def velocity(self):
        return (0.0, 0.0, 0.0)

    def battery(self):
        return (11.25, False)

    def jack_state(self):
        return self.js


@pytest.fixture
def agv_for():
    def make(robot='limo1', jack='0'):
        cfg = config_mod.load(os.path.join(PKG, 'config', f'{robot}.yaml'))
        io = FakeIO(jack)
        out = []
        a = Agv(cfg, io, lambda sub, msg: out.append((sub, msg)), Log(), clock=lambda: CLOCK[0])
        return a, io, out, lp.HeaderFactory(cfg.manufacturer, cfg.serial_number)
    return make


CLOCK = [1000.0]


def action_status(out, aid):
    return [x for x in last_state(out)['actionStates'] if x['actionId'] == aid][0]['actionStatus']


def last_state(out):
    return [msg for sub, msg in out if sub == 'state'][-1]


def valid(out):
    for sub, msg in out:
        assert schema.errors(sub, msg) == [], (sub, schema.errors(sub, msg))


def test_shared_files_identical_to_laptop():
    for rel in ('vda5050/protocol.py', 'mqtt_link.py'):
        a = os.path.join(PKG, 'fleet_vda5050_robot', rel)
        b = os.path.join(LAPTOP, 'fleet_vda5050_bridge', rel)
        assert filecmp.cmp(a, b, shallow=False), f'{rel} differs from the laptop copy'


def test_navigation_order_accept_drive_succeed(agv_for):
    a, io, out, h = agv_for()
    o = m.navigation_order(h, 'limo1-o1', (0.0, 2.9, math.pi), (1.0, 2.9, 0.0), 'L1', 0.25, 0.15)
    a.on_order(o)
    s = last_state(out)
    assert s['orderId'] == 'limo1-o1' and s['lastNodeId'] == 'limo1-o1-start'
    assert [n['nodeId'] for n in s['nodeStates']] == ['limo1-o1-goal'] and len(s['edgeStates']) == 1
    assert io.nav_calls == [(1.0, 2.9, 0.0)]
    io.nav_cb('SUCCEEDED', 'ok')
    s = last_state(out)
    assert s['lastNodeId'] == 'limo1-o1-goal' and s['nodeStates'] == [] and s['edgeStates'] == []
    assert a.idle()
    valid(out)


def test_busy_rejects_with_order_reference(agv_for):
    a, io, out, h = agv_for()
    a.on_order(m.navigation_order(h, 'o1', (0, 2.9, 0), (1, 2.9, 0), 'L1'))
    a.on_order(m.navigation_order(h, 'o2', (0, 2.9, 0), (2, 2.9, 0), 'L1'))
    s = last_state(out)
    assert s['orderId'] == 'o1'
    e = s['errors'][-1]
    assert e['errorType'] == 'orderUpdateError' and e['errorLevel'] == 'WARNING'
    assert {'referenceKey': 'orderId', 'referenceValue': 'o2'} in e['errorReferences']
    a.on_order(m.navigation_order(h, 'o1', (0, 2.9, 0), (1, 2.9, 0), 'L1'))   # same order again: ignored
    assert len(io.nav_calls) == 1
    valid(out)


def test_nav_failure_is_fatal_until_cancel(agv_for):
    a, io, out, h = agv_for()
    a.on_order(m.navigation_order(h, 'o1', (0, 2.9, 0), (60, 2.9, 0), 'L1'))
    io.nav_cb('FAILED', 'Nav2 status 6')
    s = last_state(out)
    assert any(e['errorLevel'] == 'FATAL' and e['errorType'] == 'noRouteError' for e in s['errors'])
    assert not a.idle()
    a.on_instant_actions(m.cancel_order(h, 'c1'))
    s = last_state(out)
    assert [x for x in s['actionStates'] if x['actionId'] == 'c1'][0]['actionStatus'] == 'FINISHED'
    assert a.idle()
    a.on_order(m.navigation_order(h, 'o2', (0, 2.9, 0), (1, 2.9, 0), 'L1'))   # accepted again, FATAL cleared
    s = last_state(out)
    assert s['orderId'] == 'o2' and not any(e['errorLevel'] == 'FATAL' for e in s['errors'])
    valid(out)


def test_cancel_while_driving_and_when_idle(agv_for):
    a, io, out, h = agv_for()
    a.on_instant_actions(m.cancel_order(h, 'c0'))
    s = last_state(out)
    assert [x for x in s['actionStates'] if x['actionId'] == 'c0'][0]['actionStatus'] == 'FAILED'
    assert any(e['errorType'] == 'noOrderToCancel' for e in s['errors'])
    a.on_order(m.navigation_order(h, 'o1', (0, 2.9, 0), (3, 2.9, 0), 'L1'))
    cb = io.nav_cb
    a.on_instant_actions(m.cancel_order(h, 'c1'))
    assert io.cancelled == 1
    s = last_state(out)
    assert s['nodeStates'] == [] and action_status(out, 'c1') == 'RUNNING'   # Nav2 still cancelling
    assert not a.idle()
    io.nav2_goal_ended()
    assert action_status(out, 'c1') == 'FINISHED'
    cb('CANCELED', '')                                      # late result of the cancelled goal: ignored
    assert a.idle()
    valid(out)


def test_no_new_order_until_nav2_really_stopped(agv_for):
    """Nav2's bt_navigator aborts a goal that arrives while it handles a cancel (terminate_all) - so a new
    order must wait for the cancelled goal's end (2026-10-14 RMF run: hiwonder1 goal aborted, status 6)."""
    a, io, out, h = agv_for('hiwonder1')
    a.on_order(m.navigation_order(h, 'o1', (0, 4.6, 0), (-0.47, 3.74, -1.5), 'L1'))
    a.on_instant_actions(m.cancel_order(h, 'c1'))
    a.on_order(m.navigation_order(h, 'o2', (0, 4.6, 0), (-0.47, 3.74, -1.5), 'L1'))
    s = last_state(out)
    assert s['orderId'] == 'o1' and any(e['errorType'] == 'orderUpdateError' for e in s['errors'])
    assert len(io.nav_calls) == 1                             # no Nav2 goal sent during the cancel
    io.nav2_goal_ended()
    assert action_status(out, 'c1') == 'FINISHED'
    a.on_order(m.navigation_order(h, 'o3', (0, 4.6, 0), (-0.47, 3.74, -1.5), 'L1'))
    assert last_state(out)['orderId'] == 'o3' and len(io.nav_calls) == 2
    valid(out)


def test_cancel_finishes_after_timeout_and_repeated_cancels(agv_for):
    a, io, out, h = agv_for()
    a.on_order(m.navigation_order(h, 'o1', (0, 2.9, 0), (3, 2.9, 0), 'L1'))
    a.on_instant_actions(m.cancel_order(h, 'c1'))
    a.on_instant_actions(m.cancel_order(h, 'c2'))             # second cancel while the first is pending
    a.tick()
    assert action_status(out, 'c1') == 'RUNNING' and action_status(out, 'c2') == 'RUNNING'
    CLOCK[0] += 5.1                                           # Nav2 never confirms
    a.tick()
    a.publish_state()
    assert action_status(out, 'c1') == 'FINISHED' and action_status(out, 'c2') == 'FINISHED' and a.idle()
    io.nav2_goal_ended()                                      # a very late confirmation changes nothing
    assert a.idle()
    valid(out)


def test_pick_and_drop_on_limo2(agv_for):
    a, io, out, h = agv_for('limo2', jack='0')
    a.on_order(m.action_order(h, 'p1', (2.0, 3.75, 0.0), 'L1', 'pick', 'act-p1', {'loadType': 'pallet', 'lhd': 'jack'}))
    assert io.jack_calls == ['pick'] and io.nav_calls == []
    s = last_state(out)
    assert [x for x in s['actionStates'] if x['actionId'] == 'act-p1'][0]['actionStatus'] == 'RUNNING'
    assert not a.idle()
    io.js = '1'
    io.jack_cb(True, 'UP done 3.51 s')
    s = last_state(out)
    act = [x for x in s['actionStates'] if x['actionId'] == 'act-p1'][0]
    assert act['actionStatus'] == 'FINISHED' and act['resultDescription'] == 'UP done 3.51 s'
    assert s['loads'] == [{'loadType': 'pallet', 'loadPosition': 'jack'}]
    assert {'infoType': 'jackState', 'infoLevel': 'INFO', 'infoDescription': '1'} in s['information']
    a.on_order(m.action_order(h, 'd1', (2.0, 3.75, 0.0), 'L1', 'drop', 'act-d1'))
    io.js = '0'
    io.jack_cb(False, 'refused: not settled')
    s = last_state(out)
    assert [x for x in s['actionStates'] if x['actionId'] == 'act-d1'][0]['actionStatus'] == 'FAILED'
    valid(out)


def test_pick_on_robot_without_jack_fails(agv_for):
    a, io, out, h = agv_for('limo1')
    a.on_order(m.action_order(h, 'p1', (0, 2.9, 0), 'L1', 'pick', 'act-p1'))
    s = last_state(out)
    assert [x for x in s['actionStates'] if x['actionId'] == 'act-p1'][0]['actionStatus'] == 'FAILED'
    assert io.jack_calls == [] and a.idle()


def test_init_position_and_state_request(agv_for):
    a, io, out, h = agv_for('hiwonder2')
    a.on_instant_actions(m.init_position(h, 'i1', 0.0, 5.4, -math.pi / 2, 'L1'))
    assert io.inits == [(0.0, 5.4, pytest.approx(-math.pi / 2))]
    a.on_instant_actions(m.state_request(h, 's1'))
    s = last_state(out)
    st = {x['actionId']: x['actionStatus'] for x in s['actionStates']}
    assert st['i1'] == 'FINISHED' and st['s1'] == 'FINISHED'
    valid(out)


def test_free_heading_for_hiwonder2(agv_for):
    a, io, out, h = agv_for('hiwonder2')
    io.p = (0.0, 5.4, -math.pi / 2, True)
    a.on_order(m.navigation_order(h, 'o1', (0, 5.4, -1.57), (1.0, 5.4, 0.0), 'L1', allowed_deviation_theta=3.1))
    assert io.nav_calls[0][2] == pytest.approx(-math.pi / 2)    # keeps its heading, does not turn to 0


def test_wrong_identity_and_map_ignored_or_rejected(agv_for):
    a, io, out, h = agv_for('limo1')
    other = lp.HeaderFactory('AgileX', 'limo2')
    a.on_order(m.navigation_order(other, 'x', (0, 0, 0), (1, 1, 0), 'L1'))
    assert io.nav_calls == []
    a.on_order(m.navigation_order(h, 'y', (0, 0, 0), (1, 1, 0), 'OTHER_MAP'))
    assert io.nav_calls == [] and last_state(out)['errors'][-1]['errorType'] == 'validationError'


def test_state_and_visualization_content(agv_for):
    a, io, out, h = agv_for('hiwonder1')
    st, vis = a.build_state(), a.build_visualization()
    assert schema.errors('state', st) == [] and schema.errors('visualization', vis) == []
    assert st['batteryState']['batteryVoltage'] == 11.25
    assert st['agvPosition']['localizationScore'] == 0.97 and st['agvPosition']['mapId'] == 'L1'
    assert st['driving'] is False and st['operatingMode'] == 'AUTOMATIC'
    assert vis['agvPosition']['x'] == 0.0 and vis['velocity'] == {'vx': 0.0, 'vy': 0.0, 'omega': 0.0}
    c = a.connection('ONLINE')
    assert schema.errors('connection', c) == []


def test_instant_history_is_bounded(agv_for):
    a, io, out, h = agv_for()
    for i in range(30):
        a.on_instant_actions(m.state_request(h, f's{i}'))
    assert len([x for x in last_state(out)['actionStates']]) <= 3


def test_numbers_rounded_and_busy_flag(agv_for):
    a, io, out, h = agv_for()
    io.p = (0.025567310491725, 2.868971320155352, 0.109312719964941, True)
    v = a.build_visualization()
    assert v['agvPosition']['x'] == 0.0256 and v['agvPosition']['y'] == 2.869 and v['agvPosition']['theta'] == 0.1093
    assert not a.busy()                                       # idle, standing still -> reduced visualization rate
    a.on_order(m.navigation_order(h, 'o1', (0, 2.9, 0), (3, 2.9, 0), 'L1'))
    assert a.busy()
    io.nav_cb('SUCCEEDED', '')
    assert not a.busy()
    valid([('visualization', v)] + out)


def test_goal_cancelled_by_watchdog_is_reported(agv_for):
    """rmf_watchdog cancels the Nav2 goal when the FMS heartbeat is lost - the order must FAIL (FATAL), not hang."""
    a, io, out, h = agv_for()
    a.on_order(m.navigation_order(h, 'o1', (0, 2.9, 0), (3, 2.9, 0), 'L1'))
    io.nav_cb('CANCELED', 'Nav2 status 5')
    s = last_state(out)
    assert any(e['errorType'] == 'noRouteError' and e['errorLevel'] == 'FATAL' for e in s['errors'])
    assert not a.navigating
    a.on_instant_actions(m.cancel_order(h, 'c1'))            # the laptop clears it ...
    assert action_status(out, 'c1') == 'FINISHED' and a.idle()
    a.on_order(m.navigation_order(h, 'o2', (0, 2.9, 0), (1, 2.9, 0), 'L1'))   # ... and the next goal is accepted
    assert last_state(out)['orderId'] == 'o2' and len(io.nav_calls) == 2
    valid(out)
