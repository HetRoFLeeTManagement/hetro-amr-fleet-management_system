"""Robot-side configuration (one YAML per robot, config/<robot>.yaml). No ROS."""

from dataclasses import dataclass
from typing import Optional

import yaml

from .vda5050.protocol import check_name, vda_topic, heartbeat_topic, VDA_VERSION, INTERFACE_NAME

BATTERY_TYPES = ('limo_status', 'uint16_mv', 'battery_state')


@dataclass
class BatteryConfig:
    topic: str
    type: str
    empty_v: float
    full_v: float


@dataclass
class JackConfig:
    state_topic: str
    up_service: str
    down_service: str
    load_type: str = 'pallet'
    lhd: str = 'jack'


@dataclass
class RobotSideConfig:
    name: str
    manufacturer: str
    serial_number: str
    fleet: str
    base_frame: str
    battery: Optional[BatteryConfig]
    jack: Optional[JackConfig] = None
    map_id: str = 'L1'
    map_frame: str = 'map'
    version: str = VDA_VERSION
    interface_name: str = INTERFACE_NAME
    # ROS names on the robot
    nav_action: str = ''
    amcl_topic: str = ''
    odom_topic: str = ''
    initialpose_topic: str = ''
    heartbeat_topic: str = '/rmf_fleet_heartbeat'
    relay_heartbeat: bool = True
    # MQTT
    mqtt_host: str = '192.168.0.140'
    mqtt_port: int = 1883
    mqtt_keepalive_s: int = 5
    mqtt_username: str = ''
    mqtt_password: str = ''
    client_id: str = ''
    # rates / freshness
    visualization_hz: float = 5.0
    visualization_idle_hz: float = 2.5   # idle (no order, not moving): fewer pose messages, < 0.5 s old for RMF
    state_period_s: float = 1.0
    pose_max_age_s: float = 1.0
    data_max_age_s: float = 5.0          # battery / jack older than this = unknown

    def topic(self, subtopic):
        return vda_topic(self.manufacturer, self.serial_number, subtopic, self.interface_name)

    def heartbeat_mqtt_topic(self):
        return heartbeat_topic(self.fleet)


def load(path) -> RobotSideConfig:
    with open(path) as f:
        y = yaml.safe_load(f) or {}
    r, m, ros, rates = (y.get(k) or {} for k in ('robot', 'mqtt', 'ros', 'rates'))
    name = check_name(str(r['name']), 'robot name')
    b = r.get('battery')
    battery = None
    if b:
        battery = BatteryConfig(str(b['topic']), str(b['type']), float(b['empty_v']), float(b['full_v']))
        if battery.type not in BATTERY_TYPES or battery.full_v <= battery.empty_v:
            raise ValueError(f'{name}: bad battery config {b}')
    j = r.get('jack')
    jack = JackConfig(state_topic=str(j['state_topic']), up_service=str(j['up_service']),
                      down_service=str(j['down_service']), load_type=str(j.get('load_type', 'pallet')),
                      lhd=str(j.get('lhd', 'jack'))) if j else None
    cfg = RobotSideConfig(
        name=name, manufacturer=check_name(str(r['manufacturer']), 'manufacturer'),
        serial_number=check_name(str(r.get('serial_number', name)), 'serial_number'),
        fleet=check_name(str(r['fleet']), 'fleet'), base_frame=str(r['base_frame']), battery=battery, jack=jack,
        map_id=str(r.get('map_id', 'L1')), map_frame=str(ros.get('map_frame', 'map')),
        nav_action=str(ros.get('nav_action', f'/{name}/navigate_to_pose')),
        amcl_topic=str(ros.get('amcl_topic', f'/{name}/amcl_pose')),
        odom_topic=str(ros.get('odom_topic', f'/{name}/odom')),
        initialpose_topic=str(ros.get('initialpose_topic', f'/{name}/initialpose')),
        heartbeat_topic=str(ros.get('heartbeat_topic', '/rmf_fleet_heartbeat')),
        relay_heartbeat=bool(ros.get('relay_heartbeat', True)),
        mqtt_host=str(m.get('host', '192.168.0.140')), mqtt_port=int(m.get('port', 1883)),
        mqtt_keepalive_s=int(m.get('keepalive_s', 5)), mqtt_username=str(m.get('username') or ''),
        mqtt_password=str(m.get('password') or ''), client_id=str(m.get('client_id') or f'vda5050_{name}'),
        visualization_hz=float(rates.get('visualization_hz', 5.0)),
        visualization_idle_hz=float(rates.get('visualization_idle_hz', 2.5)), state_period_s=float(rates.get('state_period_s', 1.0)),
        pose_max_age_s=float(rates.get('pose_max_age_s', 1.0)), data_max_age_s=float(rates.get('data_max_age_s', 5.0)),
    )
    return cfg
