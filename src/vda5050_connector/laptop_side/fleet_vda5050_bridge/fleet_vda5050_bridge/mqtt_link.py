"""One MQTT client connection (paho-mqtt) shared by the whole bridge. No ROS imports.

* One TCP connection to the broker, opened once and kept open; paho's network thread
  (loop_start) reconnects by itself (1..5 s back-off) after a broker restart or Wi-Fi drop.
* Subscriptions are remembered and re-sent after every reconnect.
* Optional Last Will (published by the BROKER if this client vanishes) and "birth" messages
  (published by us after every successful connect).
* Payloads are JSON; callbacks get (topic, dict or None, raw bytes).
Works with paho-mqtt 1.5/1.6 (Ubuntu 22.04 apt) and 2.x.
"""

import json
import threading

import paho.mqtt.client as mqtt


class MqttLink:
    def __init__(self, host: str, port: int, client_id: str, keepalive_s: int = 5,
                 username: str = '', password: str = '', logger=None, will=None, birth=()):
        """will = (topic, dict, qos, retain) or None; birth = [(topic, dict, qos, retain), ...]."""
        self.host, self.port, self.keepalive_s = host, int(port), int(keepalive_s)
        self.log = logger
        self._birth = list(birth)
        self._subs = {}                       # topic filter -> (qos, callback)
        self._lock = threading.Lock()
        self._connected = threading.Event()
        try:                                  # paho >= 2.0 needs the callback API version
            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id=client_id,
                                      clean_session=True)
        except AttributeError:                # paho 1.x
            self.client = mqtt.Client(client_id=client_id, clean_session=True)
        if username:
            self.client.username_pw_set(username, password or None)
        if will:
            topic, obj, qos, retain = will
            self.client.will_set(topic, json.dumps(obj), qos=qos, retain=retain)
        self.client.reconnect_delay_set(min_delay=1, max_delay=5)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self.client.connect_async(self.host, self.port, keepalive=self.keepalive_s)
        self.client.loop_start()
        self._info(f'MQTT: connecting to {self.host}:{self.port} (keep-alive {self.keepalive_s} s)')

    def wait_connected(self, timeout: float) -> bool:
        return self._connected.wait(timeout)

    @property
    def connected(self) -> bool:
        return self._connected.is_set()

    def stop(self, goodbye=()):
        """Publish `goodbye` messages (e.g. OFFLINE) and disconnect cleanly - then the broker does
        NOT send the Last Will."""
        for topic, obj, qos, retain in goodbye:
            info = self.publish_json(topic, obj, qos, retain)
            if info is not None and qos > 0:
                try:
                    info.wait_for_publish()
                except Exception:      # noqa: BLE001
                    pass
        self.client.disconnect()
        self.client.loop_stop()

    # ------------------------------------------------------------------ pub / sub
    def subscribe(self, topic_filter: str, callback, qos: int = 0):
        """callback(topic: str, payload: dict | None, raw: bytes) - runs on paho's network thread."""
        def _cb(_client, _userdata, msg):
            try:
                obj = json.loads(msg.payload.decode('utf-8')) if msg.payload else None
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._warn(f'MQTT: non-JSON payload on {msg.topic} ignored')
                obj = None
            try:
                callback(msg.topic, obj, msg.payload)
            except Exception as e:   # noqa: BLE001 - never kill paho's thread
                self._error(f'MQTT callback for {msg.topic} failed: {e!r}')
        with self._lock:
            self._subs[topic_filter] = qos
        self.client.message_callback_add(topic_filter, _cb)
        if self.connected:
            self.client.subscribe(topic_filter, qos)

    def publish_json(self, topic: str, obj: dict, qos: int = 0, retain: bool = False):
        """Returns paho's MQTTMessageInfo, or None if not connected (message dropped)."""
        if not self.connected:
            self._warn(f'MQTT: not connected - dropped message for {topic}')
            return None
        info = self.client.publish(topic, json.dumps(obj, separators=(',', ':')), qos=qos, retain=retain)
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            self._warn(f'MQTT: publish to {topic} failed: {mqtt.error_string(info.rc)}')
            return None
        return info

    # ------------------------------------------------------------------ paho callbacks
    def _on_connect(self, client, _userdata, _flags, rc):
        if rc != 0:
            self._error(f'MQTT: connection refused: {mqtt.connack_string(rc)}')
            return
        self._connected.set()
        with self._lock:
            subs = list(self._subs.items())
        for topic_filter, qos in subs:
            client.subscribe(topic_filter, qos)
        for topic, obj, qos, retain in self._birth:
            client.publish(topic, json.dumps(obj(), separators=(',', ':')) if callable(obj)
                           else json.dumps(obj, separators=(',', ':')), qos=qos, retain=retain)
        self._info(f'MQTT: connected to {self.host}:{self.port}, {len(subs)} subscription(s)')

    def _on_disconnect(self, _client, _userdata, rc):
        was = self.connected
        self._connected.clear()
        if rc != 0 and was:
            # paho passes rc=1 for any unexpected loss (its error_string calls that "Out of memory" - misleading)
            why = 'unexpected disconnect: network, broker restart, or another client with the same id'
            self._warn(f'MQTT: connection lost (rc={rc}, {why}) - reconnecting')

    # ------------------------------------------------------------------ logging
    def _info(self, s):
        if self.log:
            self.log.info(s)

    def _warn(self, s):
        if self.log:
            self.log.warning(s)

    def _error(self, s):
        if self.log:
            self.log.error(s)
