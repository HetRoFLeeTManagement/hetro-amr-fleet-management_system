"""Read a VDA 5050 `state` message (AGV -> master) and decide what happened to a command we sent.

Pure Python, no ROS. Rules from VDA 5050 2.0.0 section 6.10 and from how the robot-side connector
(InOrbit vda5050_controller.py) reports:
  * order accepted      -> state.orderId == our orderId
  * order finished      -> nodeStates and edgeStates empty and lastNodeId == our goal node
  * order rejected      -> a WARNING error of type validationError/orderUpdateError/noRouteError that
                           references our orderId (or one of our node ids); state.orderId stays the old one
  * navigation failed   -> a FATAL error while our order is the current one
  * action result       -> actionStates[actionId].actionStatus FINISHED / FAILED (+ resultDescription)
  * cancelOrder result  -> actionStates[cancelId] FINISHED, or FAILED + error noOrderToCancel
"""

PENDING, RUNNING, SUCCEEDED, FAILED = 'PENDING', 'RUNNING', 'SUCCEEDED', 'FAILED'

ACTIVE_ACTION_STATUSES = {'WAITING', 'INITIALIZING', 'RUNNING', 'PAUSED'}
# validationError = spec name; validationOrder = name used by the InOrbit connector
REJECTION_ERROR_TYPES = {'validationError', 'validationOrder', 'orderUpdateError', 'noRouteError',
                         'orderError'}
_ORDER_KEYS = {'orderId', 'order_id'}            # spec camelCase / InOrbit snake_case
_NODE_KEYS = {'nodeId', 'node_id', 'lastNodeId'}
_ACTION_KEYS = {'actionId', 'action_id'}


def _refs(error: dict):
    for r in error.get('errorReferences') or []:
        yield r.get('referenceKey'), str(r.get('referenceValue'))


def error_key(error: dict):
    """Hashable identity of an error (to tell new errors from ones that were already there)."""
    return (error.get('errorType'), error.get('errorLevel'), error.get('errorDescription'),
            tuple(sorted(_refs(error))))


def error_refers_to_order(error: dict, order_id: str) -> bool:
    for key, value in _refs(error):
        if key in _ORDER_KEYS and value == order_id:
            return True
        if key in _NODE_KEYS and value.startswith(order_id + '-'):   # our node ids are '<order>-...'
            return True
    return order_id in (error.get('errorDescription') or '')


def describe(error: dict) -> str:
    return f"{error.get('errorType')} ({error.get('errorLevel')}): {error.get('errorDescription', '')}".strip()


def order_rejection(state: dict, order_id: str, baseline=frozenset()):
    """Text of the rejection of `order_id`, or None. `baseline` = error_key()s present before the
    order was sent; a NEW rejection-type error without references also counts."""
    for err in state.get('errors') or []:
        if err.get('errorType') not in REJECTION_ERROR_TYPES:
            continue
        if error_refers_to_order(err, order_id):
            return describe(err)
        if error_key(err) not in baseline and not list(_refs(err)):
            return describe(err)
    return None


def fatal_error(state: dict):
    for err in state.get('errors') or []:
        if err.get('errorLevel') == 'FATAL':
            return describe(err)
    return None


def nav_outcome(state: dict, order_id: str, goal_node_id: str, baseline=frozenset()):
    """(status, detail) of a navigation order."""
    if not state:
        return PENDING, 'no state from the robot yet'
    if state.get('orderId') != order_id:
        rej = order_rejection(state, order_id, baseline)
        if rej:
            return FAILED, f'order rejected: {rej}'
        return PENDING, 'robot has not accepted the order yet'
    fatal = fatal_error(state)
    if fatal:
        return FAILED, fatal
    nodes, edges = state.get('nodeStates') or [], state.get('edgeStates') or []
    if not nodes and not edges and state.get('lastNodeId') == goal_node_id:
        return SUCCEEDED, f'reached {goal_node_id}'
    return RUNNING, f'{len(nodes)} node(s) / {len(edges)} edge(s) to go, last node {state.get("lastNodeId")}'


def find_action_state(state: dict, action_id: str):
    for a in (state or {}).get('actionStates') or []:
        if a.get('actionId') == action_id:
            return a
    return None


def action_outcome(state: dict, order_id: str, action_id: str, baseline=frozenset()):
    """(status, detail) of a node action (pick / drop) sent in a one-node order."""
    if not state:
        return PENDING, 'no state from the robot yet'
    a = find_action_state(state, action_id)
    if a is None:
        if state.get('orderId') != order_id:
            rej = order_rejection(state, order_id, baseline)
            if rej:
                return FAILED, f'order rejected: {rej}'
        return PENDING, 'action not reported yet'
    status = a.get('actionStatus')
    detail = a.get('resultDescription') or status
    if status == 'FINISHED':
        return SUCCEEDED, detail
    if status == 'FAILED':
        return FAILED, detail
    fatal = fatal_error(state) if state.get('orderId') == order_id else None
    if fatal:
        return FAILED, fatal
    return RUNNING, status


def cancel_outcome(state: dict, cancel_action_id: str):
    """(status, detail) of a cancelOrder instant action. 'nothing to cancel' counts as success."""
    a = find_action_state(state, cancel_action_id)
    if a is None:
        return PENDING, 'cancelOrder not reported yet'
    status = a.get('actionStatus')
    if status == 'FINISHED':
        return SUCCEEDED, 'order cancelled'
    if status == 'FAILED':
        for err in state.get('errors') or []:
            if err.get('errorType') == 'noOrderToCancel':
                return SUCCEEDED, 'robot had no order to cancel'
        return FAILED, a.get('resultDescription') or 'cancelOrder failed'
    return RUNNING, status


def is_idle(state: dict, ignore_action_ids=()) -> bool:
    """No order in progress: no node/edge states and no unfinished order action."""
    if not state:
        return False
    if state.get('nodeStates') or state.get('edgeStates'):
        return False
    for a in state.get('actionStates') or []:
        if a.get('actionId') in ignore_action_ids:
            continue
        if a.get('actionType') in ('cancelOrder', 'initPosition', 'stateRequest', 'factsheetRequest'):
            continue                                    # instant actions do not make an order active
        if a.get('actionStatus') in ACTIVE_ACTION_STATUSES:
            return False
    return True
