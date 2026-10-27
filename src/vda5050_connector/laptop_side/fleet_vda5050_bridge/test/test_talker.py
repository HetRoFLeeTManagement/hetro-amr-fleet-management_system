"""RobotTalker command logic with a fake MQTT link and a scripted robot (no broker, no ROS)."""

import threading
import time

import pytest

from fleet_vda5050_bridge import config as config_mod
from fleet_vda5050_bridge.robot_link import RobotLink
from fleet_vda5050_bridge.talker import CommandError, RobotTalker
from fleet_vda5050_bridge.vda5050 import protocol as p
from fleet_vda5050_bridge.vda5050 import schema


class Log:
    def __init__(self):
        self.lines = []

    def info(self, s):
        self.lines.append(s)

    warning = error = info


class FakeMqtt:
    """Captures publishes; `robot` (callable) can react to them like a robot would."""
    def __init__(self):
        self.connected = True
        self.sent = []
        self.robot = None

    def publish_json(self, topic, obj, qos=0, retain=False):
        self.sent.append((topic, obj))
        if self.robot:
            threading.Thread(target=self.robot, args=(topic, obj), daemon=True).start()
        return object()


@pytest.fixture
def setup():
    cfg = config_mod.load()                      # the real config/bridge.yaml
    cfg.order_accept_s, cfg.cancel_s, cfg.action_s = 0.6, 0.6, 1.0
    link = RobotLink('limo2', stale_s=3.0)
    mq = FakeMqtt()
    t = RobotTalker(cfg.robots['limo2'], cfg, link, mq, Log())
    return cfg, link, mq, t


def online(link, **state):
    s = {'orderId': '', 'lastNodeId': '', 'nodeStates': [], 'edgeStates': [], 'actionStates': [], 'errors': [],
         'agvPosition': {'x': 0.0, 'y': 3.75, 'theta': 3.14, 'mapId': 'L1', 'positionInitialized': True}}
    s.update(state)
    link.update(p.CONNECTION, {'connectionState': 'ONLINE'})
    link.update(p.STATE, s)
    return s


def test_rejects_when_robot_offline_or_unlocalized(setup):
    _cfg, link, _mq, t = setup
    with pytest.raises(CommandError, match='nothing received'):
        t.start_navigation((1, 1, 0), t.next_gen())
    online(link, agvPosition={'x': 0, 'y': 0, 'mapId': 'L1', 'positionInitialized': False})
    with pytest.raises(CommandError, match='localized'):
        t.start_navigation((1, 1, 0), t.next_gen())
    link.update(p.CONNECTION, {'connectionState': 'CONNECTIONBROKEN'})
    with pytest.raises(CommandError, match='CONNECTIONBROKEN'):
        t.start_navigation((1, 1, 0), t.next_gen())


def test_navigation_order_sent_to_right_topic_and_valid(setup):
    _cfg, link, mq, t = setup
    online(link)
    order_id, goal_node, _ = t.start_navigation((1.0, 3.75, 0.0), t.next_gen())
    topic, order = mq.sent[-1]
    assert topic == 'uagv/v2/AgileX/limo2/order'
    assert schema.errors(p.ORDER, order) == []
    assert order['orderId'] == order_id and order['nodes'][-1]['nodeId'] == goal_node
    start = order['nodes'][0]['nodePosition']
    assert (start['x'], start['y']) == (0.0, 3.75)                 # first node = current robot pose
    assert order['edges'][0]['maxSpeed'] == 0.25                   # from bridge.yaml
    assert order['nodes'][1]['nodePosition']['allowedDeviationXY'] == 0.15


def test_follow_until_succeeded(setup):
    _cfg, link, mq, t = setup
    online(link)
    gen = t.next_gen()
    order_id, goal_node, base = t.start_navigation((1.0, 3.75, 0.0), gen)

    def robot():
        time.sleep(0.1)
        online(link, orderId=order_id, lastNodeId=f'{order_id}-start', nodeStates=[{'nodeId': goal_node}])
        time.sleep(0.1)
        online(link, orderId=order_id, lastNodeId=goal_node)
    threading.Thread(target=robot, daemon=True).start()
    assert t.follow_navigation(order_id, goal_node, base, gen)[0] == 'SUCCEEDED'


def test_not_accepted_in_time_fails(setup):
    _cfg, link, _mq, t = setup
    online(link)
    gen = t.next_gen()
    order_id, goal_node, base = t.start_navigation((1.0, 3.75, 0.0), gen)
    outcome, detail = t.follow_navigation(order_id, goal_node, base, gen)
    assert outcome == 'FAILED' and 'did not accept' in detail


def test_preemption_and_cancel_request(setup):
    _cfg, link, mq, t = setup
    online(link)
    gen = t.next_gen()
    order_id, goal_node, base = t.start_navigation((1.0, 3.75, 0.0), gen)
    t.next_gen()                                                     # a newer goal arrives
    assert t.follow_navigation(order_id, goal_node, base, gen)[0] == 'PREEMPTED'
    gen2 = t.gen()
    outcome, _ = t.follow_navigation(order_id, goal_node, base, gen2, is_cancel_requested=lambda: True)
    assert outcome == 'CANCELED'
    assert mq.sent[-1][1]['actions'][0]['actionType'] == 'cancelOrder'


def test_busy_robot_is_cancelled_before_new_order(setup):
    _cfg, link, mq, t = setup
    online(link, orderId='old', nodeStates=[{'nodeId': 'x'}])

    def robot(topic, obj):                                           # confirms the cancel
        if topic.endswith('instantActions'):
            aid = obj['actions'][0]['actionId']
            online(link, orderId='old', actionStates=[{'actionId': aid, 'actionType': 'cancelOrder',
                                                       'actionStatus': 'FINISHED'}])
    mq.robot = robot
    t.start_navigation((1.0, 3.75, 0.0), t.next_gen())
    kinds = [o.get('actions', [{}])[0].get('actionType') if 'actions' in o else 'order' for _t, o in mq.sent]
    assert kinds == ['cancelOrder', 'order']


def test_pick_success_and_refusals(setup):
    _cfg, link, mq, t = setup
    online(link)

    def robot(topic, obj):
        if topic.endswith('/order'):
            a = obj['nodes'][0]['actions'][0]
            time.sleep(0.05)
            online(link, orderId=obj['orderId'], actionStates=[{'actionId': a['actionId'], 'actionType': a['actionType'],
                                                                'actionStatus': 'FINISHED', 'resultDescription': 'UP done'}])
    mq.robot = robot
    ok, detail = t.run_load_action('pick')
    assert ok and detail == 'UP done'
    order = [o for tp, o in mq.sent if tp.endswith('/order')][-1]
    assert schema.errors(p.ORDER, order) == []
    act = order['nodes'][0]['actions'][0]
    assert act['actionType'] == 'pick' and {'key': 'loadType', 'value': 'pallet'} in act['actionParameters']

    online(link, nodeStates=[{'nodeId': 'n'}])                       # robot driving -> refused
    ok, detail = t.run_load_action('drop')
    assert not ok and 'busy' in detail


def test_pick_timeout_cancels(setup):
    _cfg, link, mq, t = setup
    online(link)
    ok, detail = t.run_load_action('pick')                           # robot never answers
    assert not ok and 'not finished' in detail
    assert mq.sent[-1][1]['actions'][0]['actionType'] == 'cancelOrder'


def test_robot_without_jack_refuses(setup):
    cfg, _link, _mq, _t = setup
    t = RobotTalker(cfg.robots['limo1'], cfg, RobotLink('limo1'), FakeMqtt(), Log())
    assert t.run_load_action('pick')[0] is False


def test_death_notice_only_counts_if_newer_than_data():
    clock = [100.0]
    link = RobotLink('limo2', stale_s=3.0, clock=lambda: clock[0])
    link.update(p.CONNECTION, {'connectionState': 'CONNECTIONBROKEN'})      # e.g. stale retained / old Last Will
    clock[0] += 0.5
    link.update(p.STATE, {'orderId': ''})                                     # ...but fresh data follows
    assert link.online()[0] is True
    clock[0] += 0.5
    link.update(p.CONNECTION, {'connectionState': 'CONNECTIONBROKEN'})      # real death: nothing after it
    assert link.online() == (False, 'limo2 connection is CONNECTIONBROKEN')
    clock[0] += 0.5
    link.update(p.CONNECTION, {'connectionState': 'ONLINE'})
    link.update(p.VISUALIZATION, {'agvPosition': {'x': 0, 'y': 0, 'theta': 0, 'mapId': 'L1',
                                                   'positionInitialized': True}})
    assert link.online()[0] is True
    clock[0] += 5.0                                                          # silent > stale_s
    assert link.online()[0] is False


def test_same_goal_after_cancel_sends_a_new_order(setup):
    """Live bug 2026-10-14 (run 11): RMF cancelled a goal and re-sent the same one; the bridge 'kept' the cancelled
    order, the robot never moved, RMF cancelled and re-sent every 10 s for minutes."""
    _cfg, link, mq, t = setup
    online(link)

    def robot(topic, obj):
        if topic.endswith('/order'):
            online(link, orderId=obj['orderId'], nodeStates=[{'nodeId': obj['nodes'][-1]['nodeId']}])
        elif topic.endswith('instantActions'):
            aid = obj['actions'][0]['actionId']
            online(link, orderId=link.state()['orderId'], nodeStates=[],
                   actionStates=[{'actionId': aid, 'actionType': 'cancelOrder', 'actionStatus': 'FINISHED'}])
    mq.robot = robot
    goal = (-0.47, 3.74, -1.55)
    gen = t.next_gen()
    o1, g1, b1 = t.start_navigation(goal, gen)
    time.sleep(0.2)
    assert t.follow_navigation(o1, g1, b1, gen, is_cancel_requested=lambda: True)[0] == 'CANCELED'
    time.sleep(0.2)
    o2, _g2, _b2 = t.start_navigation(goal, t.next_gen())       # same goal again
    assert o2 != o1
    assert [o['orderId'] for tp, o in mq.sent if tp.endswith('/order')] == [o1, o2]


def test_same_goal_while_driving_is_kept(setup):
    _cfg, link, mq, t = setup
    online(link)
    mq.robot = lambda tp, o: online(link, orderId=o['orderId'], nodeStates=[{'nodeId': 'g'}]) if tp.endswith('/order') else None
    goal = (1.0, 3.75, 0.0)
    o1, _, _ = t.start_navigation(goal, t.next_gen())
    time.sleep(0.2)
    o2, _, _ = t.start_navigation((1.0, 3.75, 0.01), t.next_gen())
    assert o2 == o1 and len([1 for tp, _o in mq.sent if tp.endswith('/order')]) == 1
