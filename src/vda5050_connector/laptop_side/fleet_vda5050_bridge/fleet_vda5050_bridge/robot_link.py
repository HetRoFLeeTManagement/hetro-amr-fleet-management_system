"""What the laptop currently knows about one robot, from the VDA 5050 messages it publishes
(connection, state, visualization). Updated from the MQTT thread, read by ROS callbacks.
No ROS imports.

The talker only uses this for COMMAND FEEDBACK (is the robot online, where is it - for the
first node of an order - and did our order / action finish). Re-publishing robot telemetry as
ROS topics (pose, battery, ...) is the job of the listener side (next step).
"""

import threading
import time

from .vda5050 import protocol as p
from .vda5050.state_eval import error_key


class RobotLink:
    def __init__(self, name: str, stale_s: float = 3.0, clock=time.monotonic):
        self.name = name
        self.stale_s = stale_s
        self._clock = clock
        self._cond = threading.Condition()
        self._connection = None        # last connection message
        self._connection_t = None      # when it was received
        self._state = None             # last state message
        self._state_t = None
        self._vis = None               # last visualization message
        self._vis_t = None
        self._seq = 0                  # bumped on every update (waiters compare)

    # ------------------------------------------------------------------ updates (MQTT thread)
    def update(self, subtopic: str, msg: dict):
        if not isinstance(msg, dict):
            return
        now = self._clock()
        with self._cond:
            if subtopic == p.STATE:
                self._state, self._state_t = msg, now
            elif subtopic == p.VISUALIZATION:
                self._vis, self._vis_t = msg, now
            elif subtopic == p.CONNECTION:
                self._connection, self._connection_t = msg, now
            else:
                return
            self._seq += 1
            self._cond.notify_all()

    # ------------------------------------------------------------------ queries (any thread)
    def state(self):
        with self._cond:
            return self._state

    def seq(self) -> int:
        with self._cond:
            return self._seq

    def wait_update(self, seq: int, timeout: float) -> int:
        """Block until something newer than `seq` arrived or `timeout` passed; returns new seq."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq != seq, timeout)
            return self._seq

    def connection_state(self):
        with self._cond:
            return (self._connection or {}).get('connectionState')

    def last_heard_s(self):
        with self._cond:
            ts = [t for t in (self._state_t, self._vis_t) if t is not None]
        return None if not ts else self._clock() - max(ts)

    def online(self):
        """(bool, reason). Online = state or visualization received within stale_s and no OFFLINE /
        CONNECTIONBROKEN received AFTER the newest data. (A Last Will older than the robot's latest data -
        e.g. a duplicate MQTT client id kicked off, or a stale retained message - does not count.)"""
        with self._cond:
            cs = (self._connection or {}).get('connectionState')
            conn_t = self._connection_t
            data_t = max([t for t in (self._state_t, self._vis_t) if t is not None], default=None)
        if cs in ('OFFLINE', 'CONNECTIONBROKEN') and (data_t is None or conn_t is None or data_t <= conn_t):
            return False, f'{self.name} connection is {cs}'
        age = self.last_heard_s()
        if age is None:
            return False, f'nothing received from {self.name} yet'
        if age > self.stale_s:
            return False, f'{self.name} silent for {age:.1f} s'
        return True, 'online'

    def pose(self):
        """(x, y, theta, mapId) from the newest of state / visualization, or None if unknown or
        the robot says it is not localized (positionInitialized false)."""
        with self._cond:
            cands = [(t, m) for t, m in ((self._vis_t, self._vis), (self._state_t, self._state))
                     if m is not None and isinstance(m.get('agvPosition'), dict)]
        if not cands:
            return None
        _, msg = max(cands, key=lambda c: c[0])
        ap = msg['agvPosition']
        if ap.get('positionInitialized') is False:
            return None
        try:
            return float(ap['x']), float(ap['y']), float(ap.get('theta', 0.0)), ap.get('mapId')
        except (KeyError, TypeError, ValueError):
            return None

    def error_baseline(self) -> frozenset:
        st = self.state() or {}
        return frozenset(error_key(e) for e in st.get('errors') or [])
