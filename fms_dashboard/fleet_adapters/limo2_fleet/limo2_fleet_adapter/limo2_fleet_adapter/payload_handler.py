# payload_handler.py - answers RMF's load/unload handshake with the robot's screw jack (2026-10-07).
#
# A delivery task (rmf_fleet_adapter tasks/Delivery.cpp) does, per stop:
#   pickup : GoToPlace -> DispenseItem: publishes /dispenser_requests every 1 s for the WHOLE
#            phase {request_guid = task id, target_guid = handler, transporter_type = fleet}
#   dropoff: GoToPlace -> IngestItem  : the same on /ingestor_requests
# and waits - with NO timeout - for /dispenser_results or /ingestor_results with that
# request_guid: ACKNOWLEDGED, then SUCCESS (continue) or FAILED (task fails).
#
# This handler, inside the fleet adapter process:
#   * takes only requests for THIS fleet (transporter_type) and, if handlers are configured, for one of
#     OUR handlers (target_guid). handlers: [] = any: the dashboard sends no handler, the sku decides
#     which fleet bids and the winner uses its own mechanism.
#   * finds the robot by task id (update_handle.more().current_task_id() == request_guid)
#   * pickup -> jack UP, dropoff -> jack DOWN, via RobotAPI.jack_call (non-blocking)
#   * ONE jack move per request: repeats only re-send the current/final result
#     (pickup and dropoff share the task id, so jobs are keyed by (kind, request_guid))
#   * ALWAYS answers: FAILED on no robot / server unreachable / refusal / timeout
#
# A FAILED load does NOT stop an RMF delivery (seen live 2026-10-07: after the pickup FAILED
# the robot drove on to the dropoff). So when a LOAD fails the handler cancels the task itself
# (cancel_task_request on /task_api_requests) - the robot stops and runs its idle behaviour.
#
# It deliberately publishes NO dispenser/ingestor STATE messages: once a request is
# acknowledged, RMF treats any newer state that does not list it as "completed"
# (DispenseItem::_get_status) - that could turn a failed jack move into a SUCCESS.

import json
import time
import uuid

from rmf_task_msgs.msg import ApiRequest
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rmf_dispenser_msgs.msg import DispenserRequest, DispenserResult
from rmf_ingestor_msgs.msg import IngestorRequest, IngestorResult

ACK, SUCCESS, FAILED = 0, 1, 2
NAMES = {ACK: 'ACKNOWLEDGED', SUCCESS: 'SUCCESS', FAILED: 'FAILED'}
KINDS = {
    # kind: (request msg, result msg, request topic, result topic, jack action, words)
    'dispenser': (DispenserRequest, DispenserResult, 'dispenser_requests', 'dispenser_results',
                  'UP', 'pickup/load'),
    'ingestor': (IngestorRequest, IngestorResult, 'ingestor_requests', 'ingestor_results',
                 'DOWN', 'dropoff/unload'),
}
KEEP_FINISHED_S = 600.0


class PayloadHandler:
    def __init__(self, api, fleet_name, config_yaml, robot_handles, logger):
        cfg = config_yaml.get('payload_handler', {}) or {}
        self.api = api                                  # RobotAPI (an rclpy Node)
        self.fleet = fleet_name
        self.handlers = set(cfg.get('handlers', []) or [])
        self.timeout_s = float(cfg.get('timeout_s', 20.0))
        self.cancel_on_load_failure = bool(cfg.get('cancel_on_load_failure', True))
        self.robot_handles = robot_handles              # name -> EasyRobotUpdateHandle
        self.log = logger
        self.jobs = {}                                  # (kind, guid) -> job dict

        rmf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)   # = RMF Node default_qos
        self.pubs = {}
        for kind, (req_t, res_t, req_topic, res_topic, _, _) in KINDS.items():
            self.pubs[kind] = api.create_publisher(res_t, res_topic, rmf_qos)
            api.create_subscription(req_t, req_topic,
                                    lambda msg, k=kind: self._on_request(k, msg), rmf_qos)
        api.create_timer(1.0, self._check_timeouts)
        # same QoS as wms_v2.py / the dispatcher's subscription
        self.api_pub = api.create_publisher(
            ApiRequest, '/task_api_requests',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.log.info(f'Payload handler: fleet={fleet_name} handlers={sorted(self.handlers) or "any"} '
                      f'jack_robots={api.jack_robots} timeout={self.timeout_s:.0f}s')

    # -- helpers ------------------------------------------------------------------
    def _publish(self, kind, guid, status, source):
        msg = KINDS[kind][1]()
        msg.time = self.api.get_clock().now().to_msg()
        msg.request_guid = guid
        msg.source_guid = source
        msg.status = status
        self.pubs[kind].publish(msg)

    def _robot_for(self, task_id):
        for name, handle in self.robot_handles.items():
            try:
                if handle.more().current_task_id() == task_id:
                    return name
            except Exception as e:                     # noqa: BLE001
                self.log.warn(f'current_task_id() failed for {name}: {e}')
        return None

    def _finish(self, key, ok, message):
        job = self.jobs.get(key)
        if job is None or job['status'] != ACK:
            return                                      # already final (e.g. timed out)
        kind, guid = key
        job.update(status=SUCCESS if ok else FAILED, message=message, t_end=time.monotonic())
        self._publish(kind, guid, job['status'], job['source'])
        took = job['t_end'] - job['t0']
        text = (f'[{job["robot"]}] {KINDS[kind][5]} {NAMES[job["status"]]} for task {guid} '
                f'({took:.1f}s): {message}')
        (self.log.info if ok else self.log.error)(text)
        if not ok and kind == 'dispenser' and self.cancel_on_load_failure:
            self._cancel_task(guid, f'load failed: {message}')

    def _cancel_task(self, task_id, why):
        req = ApiRequest()
        req.request_id = f'{self.fleet}_payload_cancel_{uuid.uuid4().hex[:8]}'
        req.json_msg = json.dumps({'type': 'cancel_task_request', 'task_id': task_id,
                                   'labels': [f'{self.fleet} payload handler: {why}']})
        self.api_pub.publish(req)
        self.log.warn(f'Cancelling task {task_id} so the robot does not drive on unloaded ({why})')

    # -- RMF request ----------------------------------------------------------------
    def _on_request(self, kind, msg):
        if msg.transporter_type != self.fleet:
            return
        if self.handlers and msg.target_guid not in self.handlers:
            return
        key = (kind, msg.request_guid)
        job = self.jobs.get(key)
        if job is not None:
            # RMF re-publishes the request every second for the whole phase: never move
            # again, just repeat our latest answer in case it was lost.
            self._publish(kind, msg.request_guid, job['status'], job['source'])
            return

        robot = self._robot_for(msg.request_guid)
        action, words = KINDS[kind][4], KINDS[kind][5]
        job = {'status': ACK, 'robot': robot or '?', 'source': msg.target_guid,
               't0': time.monotonic(), 'message': ''}
        self.jobs[key] = job
        self._publish(kind, msg.request_guid, ACK, msg.target_guid)
        self.log.info(f'[{job["robot"]}] {words} request for task {msg.request_guid} '
                      f'at handler {msg.target_guid} -> jack {action}')

        if robot is None:
            self._finish(key, False, f'no robot of {self.fleet} is running task {msg.request_guid}')
            return
        if robot not in self.api.jack_robots:
            self._finish(key, False, f'{robot} has no jack')
            return
        self.api.jack_call(robot, action, lambda ok, text, k=key: self._finish(k, ok, text))

    def _check_timeouts(self):
        now = time.monotonic()
        for key, job in list(self.jobs.items()):
            if job['status'] == ACK and now - job['t0'] > self.timeout_s:
                self._finish(key, False, f'no answer from the jack within {self.timeout_s:.0f}s '
                                         f'- check the jack and its state (jack_ctl.py status)')
            elif job['status'] != ACK and now - job.get('t_end', now) > KEEP_FINISHED_S:
                del self.jobs[key]
