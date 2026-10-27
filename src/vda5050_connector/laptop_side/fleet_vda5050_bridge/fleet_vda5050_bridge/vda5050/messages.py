"""Builders for the VDA 5050 messages the master (laptop) sends: order and instantActions.

Every function returns a plain dict that is valid against the official 2.0.0 JSON schemas
(spec/VDA5050/json_schemas/order.schema, instantActions.schema) - see test/test_messages.py.
Pure Python, no ROS.

How RMF commands become VDA 5050 (TOPICS_AND_DATA_MAPPING.md section 3):
  * Nav2 goal (one RMF leg)  -> order: node 0 = where the robot is now, edge 1, node 2 = goal.
                                Only this leg is released (no horizon) - "no blind driving".
  * jack up / down (limo2)   -> order with ONE node (the current position) carrying a HARD
                                pick / drop action. pick/drop are node/edge actions only, the
                                spec does not allow them as instantActions (6.8.1).
  * Nav2 cancel              -> instantActions: cancelOrder
  * /initialpose             -> instantActions: initPosition
"""

import math
import uuid

from .protocol import HeaderFactory, ORDER, INSTANT_ACTIONS

HARD, SOFT, NONE = 'HARD', 'SOFT', 'NONE'


# ---------------------------------------------------------------- geometry helpers
def normalize_angle(a: float) -> float:
    """-> [-pi, pi]  (VDA 5050 theta range)."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def new_id(prefix: str) -> str:
    """Unique id for orders / actions, e.g. 'limo2-3f9c1a7e2b4d'."""
    return f'{prefix}-{uuid.uuid4().hex[:12]}'


# ---------------------------------------------------------------- building blocks
def action(action_type: str, action_id: str, blocking_type: str = HARD,
           parameters: dict = None, description: str = None) -> dict:
    """One VDA 5050 action object (order.schema #/definitions/action)."""
    if blocking_type not in (HARD, SOFT, NONE):
        raise ValueError(f'blockingType must be HARD, SOFT or NONE, not {blocking_type!r}')
    a = {'actionType': action_type, 'actionId': action_id, 'blockingType': blocking_type}
    if description:
        a['actionDescription'] = description
    if parameters:
        a['actionParameters'] = [{'key': k, 'value': v} for k, v in parameters.items()]
    return a


def node_position(x: float, y: float, map_id: str, theta: float = None,
                  allowed_deviation_xy: float = None, allowed_deviation_theta: float = None) -> dict:
    p = {'x': float(x), 'y': float(y), 'mapId': map_id}
    if theta is not None:
        p['theta'] = normalize_angle(float(theta))
    if allowed_deviation_xy is not None:
        p['allowedDeviationXY'] = float(allowed_deviation_xy)
    if allowed_deviation_theta is not None:
        p['allowedDeviationTheta'] = float(allowed_deviation_theta)
    return p


def node(node_id: str, sequence_id: int, position: dict, actions=(), released: bool = True) -> dict:
    return {'nodeId': node_id, 'sequenceId': int(sequence_id), 'released': bool(released),
            'nodePosition': position, 'actions': list(actions)}


def edge(edge_id: str, sequence_id: int, start_node_id: str, end_node_id: str,
         max_speed: float = None, actions=(), released: bool = True) -> dict:
    e = {'edgeId': edge_id, 'sequenceId': int(sequence_id), 'released': bool(released),
         'startNodeId': start_node_id, 'endNodeId': end_node_id, 'actions': list(actions)}
    if max_speed is not None and max_speed > 0:
        e['maxSpeed'] = float(max_speed)
    return e


# ---------------------------------------------------------------- orders
def navigation_order(header: HeaderFactory, order_id: str, start, goal, map_id: str,
                     max_speed: float = None, allowed_deviation_xy: float = None,
                     allowed_deviation_theta: float = None) -> dict:
    """One RMF leg as a VDA 5050 order.

    start, goal: (x, y, theta) in the map frame.
      node seq 0 '<order>-start' = current robot pose (spec 6.6: first node = where the AGV is)
      edge seq 1 '<order>-e1'
      node seq 2 '<order>-goal'  = Nav2 goal pose; allowed deviations = Nav2 goal tolerances
    All released, no horizon.
    """
    start_id, goal_id = f'{order_id}-start', f'{order_id}-goal'
    msg = header.make(ORDER)
    msg.update({
        'orderId': order_id,
        'orderUpdateId': 0,
        'nodes': [
            node(start_id, 0, node_position(start[0], start[1], map_id, start[2])),
            node(goal_id, 2, node_position(goal[0], goal[1], map_id, goal[2],
                                           allowed_deviation_xy, allowed_deviation_theta)),
        ],
        'edges': [edge(f'{order_id}-e1', 1, start_id, goal_id, max_speed)],
    })
    return msg


def goal_node_id(order_id: str) -> str:
    return f'{order_id}-goal'


def action_order(header: HeaderFactory, order_id: str, here, map_id: str, action_type: str,
                 action_id: str, parameters: dict = None, blocking_type: str = HARD) -> dict:
    """A one-node order at the robot's current position that runs a single node action
    (pick / drop for the limo2 jack). here = (x, y, theta)."""
    msg = header.make(ORDER)
    msg.update({
        'orderId': order_id,
        'orderUpdateId': 0,
        'nodes': [node(f'{order_id}-here', 0, node_position(here[0], here[1], map_id, here[2]),
                       actions=[action(action_type, action_id, blocking_type, parameters)])],
        'edges': [],
    })
    return msg


# ---------------------------------------------------------------- instant actions
def instant_actions(header: HeaderFactory, actions) -> dict:
    msg = header.make(INSTANT_ACTIONS)
    msg['actions'] = list(actions)
    return msg


def cancel_order(header: HeaderFactory, action_id: str) -> dict:
    """Stop as soon as possible and delete the order (spec 6.6.3)."""
    return instant_actions(header, [action('cancelOrder', action_id, HARD)])


def init_position(header: HeaderFactory, action_id: str, x: float, y: float, theta: float,
                  map_id: str, last_node_id: str = '') -> dict:
    """Reset the AGV pose (spec 6.8.1: parameters x, y, theta, mapId, lastNodeId)."""
    return instant_actions(header, [action('initPosition', action_id, HARD, {
        'x': float(x), 'y': float(y), 'theta': normalize_angle(float(theta)),
        'mapId': map_id, 'lastNodeId': last_node_id})])


def state_request(header: HeaderFactory, action_id: str) -> dict:
    return instant_actions(header, [action('stateRequest', action_id, NONE)])


# ---------------------------------------------------------------- fleet extension (not VDA 5050)
def heartbeat(fleet: str, seq: int, timestamp: str) -> dict:
    """Laptop -> robots on fms/v1/heartbeat/<fleet>. The robot side turns it back into the local
    /rmf_fleet_heartbeat so the existing rmf_watchdog.py keeps working unchanged."""
    return {'fleet': fleet, 'seq': int(seq), 'timestamp': timestamp}
