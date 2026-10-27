"""Every message the laptop sends must be valid against the official VDA 5050 2.0.0 JSON schemas."""

import json
import math

import pytest

from fleet_vda5050_bridge.vda5050 import messages as m
from fleet_vda5050_bridge.vda5050 import protocol as p
from fleet_vda5050_bridge.vda5050 import schema


@pytest.fixture
def hdr():
    return p.HeaderFactory('AgileX', 'limo2')


def assert_valid(subtopic, msg):
    json.loads(json.dumps(msg))                       # serialisable as JSON
    assert schema.errors(subtopic, msg) == []


def test_navigation_order_is_valid_and_shaped(hdr):
    o = m.navigation_order(hdr, 'limo2-abc', (0.62, 3.74, math.pi), (2.0, 3.75, 3.5), 'L1',
                           max_speed=0.25, allowed_deviation_xy=0.15)
    assert_valid(p.ORDER, o)
    assert [n['sequenceId'] for n in o['nodes']] == [0, 2]
    assert [e['sequenceId'] for e in o['edges']] == [1]
    assert all(n['released'] for n in o['nodes']) and all(e['released'] for e in o['edges'])
    assert o['edges'][0]['startNodeId'] == o['nodes'][0]['nodeId']
    assert o['edges'][0]['endNodeId'] == o['nodes'][1]['nodeId'] == m.goal_node_id('limo2-abc')
    assert o['nodes'][1]['nodePosition']['allowedDeviationXY'] == 0.15
    assert -math.pi <= o['nodes'][1]['nodePosition']['theta'] <= math.pi     # 3.5 rad normalised
    assert o['edges'][0]['maxSpeed'] == 0.25
    assert o['orderUpdateId'] == 0 and o['version'] == '2.0.0'


def test_navigation_order_optional_fields_left_out(hdr):
    o = m.navigation_order(hdr, 'x', (0, 0, 0), (1, 1, 0), 'L1')
    assert 'maxSpeed' not in o['edges'][0]
    assert 'allowedDeviationXY' not in o['nodes'][1]['nodePosition']
    assert_valid(p.ORDER, o)


def test_pick_order_one_node_with_hard_action(hdr):
    o = m.action_order(hdr, 'limo2-pick-1', (2.0, 3.75, 3.14), 'L1', 'pick', 'act-1',
                       {'loadType': 'pallet', 'lhd': 'jack'})
    assert_valid(p.ORDER, o)
    assert len(o['nodes']) == 1 and o['edges'] == []
    act = o['nodes'][0]['actions'][0]
    assert act['actionType'] == 'pick' and act['blockingType'] == 'HARD'
    assert {'key': 'loadType', 'value': 'pallet'} in act['actionParameters']


def test_instant_actions_valid(hdr):
    assert_valid(p.INSTANT_ACTIONS, m.cancel_order(hdr, 'c1'))
    ip = m.init_position(hdr, 'i1', 1.0, 2.0, 7.0, 'L1')
    assert_valid(p.INSTANT_ACTIONS, ip)
    params = {kv['key']: kv['value'] for kv in ip['actions'][0]['actionParameters']}
    assert set(params) == {'x', 'y', 'theta', 'mapId', 'lastNodeId'}
    assert abs(params['theta']) <= math.pi
    assert_valid(p.INSTANT_ACTIONS, m.state_request(hdr, 's1'))


def test_header_ids_count_per_subtopic(hdr):
    a = hdr.make(p.ORDER)['headerId']
    b = hdr.make(p.ORDER)['headerId']
    c = hdr.make(p.INSTANT_ACTIONS)['headerId']
    assert (a, b, c) == (0, 1, 0)


def test_timestamp_roundtrip():
    ts = p.iso_timestamp()
    assert ts.endswith('Z') and len(ts) == len('2026-10-12T09:15:03.120Z')
    assert p.parse_timestamp(ts).tzinfo is not None
    assert p.parse_timestamp('2017-04-15T11:40:03.12Z').microsecond == 120000


def test_topics():
    assert p.vda_topic('AgileX', 'limo2', p.ORDER) == 'uagv/v2/AgileX/limo2/order'
    assert p.heartbeat_topic('limo2_fleet') == 'fms/v1/heartbeat/limo2_fleet'
    with pytest.raises(ValueError):
        p.vda_topic('Agile/X', 'limo2', p.ORDER)       # '/' would break the topic levels
    with pytest.raises(ValueError):
        p.vda_topic('AgileX', 'limo2', 'orders')


def test_invalid_message_is_caught(hdr):
    o = m.navigation_order(hdr, 'x', (0, 0, 0), (1, 1, 0), 'L1')
    del o['nodes'][0]['released']
    o['edges'][0]['actions'][:] = [{'actionType': 'pick'}]          # missing actionId / blockingType
    errs = schema.errors(p.ORDER, o)
    assert any('released' in e for e in errs) and any('actionId' in e for e in errs)


def test_official_state_schema_loads_despite_upstream_trailing_comma():
    assert schema.validator(p.STATE) is not None
