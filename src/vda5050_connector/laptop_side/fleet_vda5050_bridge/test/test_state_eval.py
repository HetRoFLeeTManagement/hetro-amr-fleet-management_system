"""Deciding command outcomes from VDA 5050 state messages (shapes as sent by the InOrbit connector)."""

from fleet_vda5050_bridge.vda5050 import state_eval as ev

OID, GOAL = 'limo2-aaa', 'limo2-aaa-goal'


def st(**kw):
    s = {'orderId': '', 'lastNodeId': '', 'nodeStates': [], 'edgeStates': [], 'actionStates': [], 'errors': []}
    s.update(kw)
    return s


def test_pending_until_robot_shows_our_order():
    assert ev.nav_outcome(None, OID, GOAL)[0] == ev.PENDING
    assert ev.nav_outcome(st(orderId='older'), OID, GOAL)[0] == ev.PENDING


def test_running_then_succeeded():
    running = st(orderId=OID, lastNodeId=f'{OID}-start', nodeStates=[{'nodeId': GOAL}], edgeStates=[{'edgeId': 'e'}])
    assert ev.nav_outcome(running, OID, GOAL)[0] == ev.RUNNING
    assert ev.nav_outcome(st(orderId=OID, lastNodeId=GOAL), OID, GOAL)[0] == ev.SUCCEEDED


def test_finished_but_not_at_goal_is_not_success():
    assert ev.nav_outcome(st(orderId=OID, lastNodeId=f'{OID}-start'), OID, GOAL)[0] == ev.RUNNING


def test_fatal_error_fails():
    s = st(orderId=OID, nodeStates=[{'nodeId': GOAL}],
           errors=[{'errorType': 'noRouteError', 'errorLevel': 'FATAL', 'errorDescription': 'Failed to reach current node.'}])
    assert ev.nav_outcome(s, OID, GOAL)[0] == ev.FAILED


def test_rejection_with_camel_or_snake_reference():
    for key in ('orderId', 'order_id'):
        s = st(orderId='other', errors=[{'errorType': 'orderUpdateError', 'errorLevel': 'WARNING',
                                         'errorReferences': [{'referenceKey': key, 'referenceValue': OID}]}])
        status, detail = ev.nav_outcome(s, OID, GOAL)
        assert status == ev.FAILED and 'orderUpdateError' in detail


def test_rejection_by_node_reference():
    s = st(errors=[{'errorType': 'noRouteError', 'errorLevel': 'WARNING',
                    'errorReferences': [{'referenceKey': 'node_id', 'referenceValue': f'{OID}-start'}]}])
    assert ev.nav_outcome(s, OID, GOAL)[0] == ev.FAILED


def test_old_unreferenced_rejection_ignored_but_new_one_counts():
    old = {'errorType': 'validationOrder', 'errorLevel': 'WARNING', 'errorDescription': 'old'}
    s = st(orderId='other', errors=[old])
    baseline = frozenset({ev.error_key(old)})
    assert ev.nav_outcome(s, OID, GOAL, baseline)[0] == ev.PENDING
    assert ev.nav_outcome(s, OID, GOAL, frozenset())[0] == ev.FAILED


def test_action_outcomes():
    a = lambda status, res=None: st(orderId=OID, actionStates=[dict(actionId='p1', actionType='pick',
                                                                    actionStatus=status, **({'resultDescription': res} if res else {}))])
    assert ev.action_outcome(st(), OID, 'p1')[0] == ev.PENDING
    assert ev.action_outcome(a('RUNNING'), OID, 'p1')[0] == ev.RUNNING
    assert ev.action_outcome(a('FINISHED', 'UP done'), OID, 'p1') == (ev.SUCCEEDED, 'UP done')
    assert ev.action_outcome(a('FAILED', 'jack UNKNOWN'), OID, 'p1') == (ev.FAILED, 'jack UNKNOWN')


def test_cancel_outcomes():
    c = lambda status, errs=(): st(actionStates=[{'actionId': 'c1', 'actionType': 'cancelOrder', 'actionStatus': status}],
                                   errors=list(errs))
    assert ev.cancel_outcome(st(), 'c1')[0] == ev.PENDING
    assert ev.cancel_outcome(c('FINISHED'), 'c1')[0] == ev.SUCCEEDED
    nothing = {'errorType': 'noOrderToCancel', 'errorLevel': 'WARNING'}
    assert ev.cancel_outcome(c('FAILED', [nothing]), 'c1')[0] == ev.SUCCEEDED
    assert ev.cancel_outcome(c('FAILED'), 'c1')[0] == ev.FAILED


def test_idle():
    assert not ev.is_idle(None)
    assert ev.is_idle(st())
    assert not ev.is_idle(st(nodeStates=[{'nodeId': 'n'}]))
    assert not ev.is_idle(st(actionStates=[{'actionId': 'p', 'actionType': 'pick', 'actionStatus': 'RUNNING'}]))
    assert ev.is_idle(st(actionStates=[{'actionId': 'c', 'actionType': 'cancelOrder', 'actionStatus': 'RUNNING'}]))
    assert ev.is_idle(st(actionStates=[{'actionId': 'p', 'actionType': 'pick', 'actionStatus': 'FINISHED'}]))
