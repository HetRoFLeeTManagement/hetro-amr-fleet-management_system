"""Load config/bridge.yaml into typed objects. No ROS imports."""

import os
from dataclasses import dataclass, field
from typing import Dict, Optional

import yaml

from .vda5050.protocol import check_name, vda_topic, VDA_VERSION, INTERFACE_NAME


@dataclass
class JackConfig:
    load_type: str = 'pallet'
    lhd: str = 'jack'


BATTERY_TYPES = ('limo_status', 'uint16_mv', 'battery_state')


@dataclass
class BatteryConfig:
    topic: str
    type: str
    empty_v: float
    full_v: float

    def volts_from_charge(self, percent: float) -> float:
        """Inverse of the RMF adapters' SoC formula (soc = (V - empty) / (full - empty))."""
        return self.empty_v + max(0.0, min(100.0, percent)) / 100.0 * (self.full_v - self.empty_v)


@dataclass
class RobotConfig:
    name: str
    manufacturer: str
    serial_number: str
    fleet: str
    max_speed: Optional[float] = None
    allowed_deviation_xy: Optional[float] = None
    allowed_deviation_theta: Optional[float] = None
    jack: Optional[JackConfig] = None
    base_frame: str = ''
    battery: Optional[BatteryConfig] = None

    def topic(self, subtopic: str, interface_name: str = INTERFACE_NAME) -> str:
        return vda_topic(self.manufacturer, self.serial_number, subtopic, interface_name)


@dataclass
class BridgeConfig:
    mqtt_host: str = 'localhost'
    mqtt_port: int = 1883
    mqtt_client_id: str = 'fms_vda5050_talker'
    mqtt_keepalive_s: int = 5
    mqtt_username: str = ''
    mqtt_password: str = ''
    interface_name: str = INTERFACE_NAME
    version: str = VDA_VERSION
    map_id: str = 'L1'
    ros_prefix: str = ''
    heartbeat_topic: str = '/rmf_fleet_heartbeat'
    order_accept_s: float = 5.0
    cancel_s: float = 5.0
    action_s: float = 15.0
    link_stale_s: float = 3.0
    robot_states_topic: str = '/vda5050/robot_states'
    strict_schema: bool = True
    stamp: str = 'receive'
    amcl_pose_rate_hz: float = 2.0
    missing_score_cov: float = 0.05
    publish_odom: bool = True
    robots: Dict[str, RobotConfig] = field(default_factory=dict)

    def ros_name(self, robot: str, leaf: str) -> str:
        """'/limo2/navigate_to_pose' (or '/vda/limo2/navigate_to_pose' with prefix '/vda')."""
        return f"{self.ros_prefix.rstrip('/')}/{robot}/{leaf}"

    def ros_topic(self, absolute: str) -> str:
        """Prefix an absolute topic from the config, e.g. '/limo2_status' -> '/vda/limo2_status'."""
        return f"{self.ros_prefix.rstrip('/')}{absolute}"

    def robot_by_identity(self, manufacturer: str, serial_number: str) -> Optional[RobotConfig]:
        for r in self.robots.values():
            if r.manufacturer == manufacturer and r.serial_number == serial_number:
                return r
        return None


def default_config_path() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('fleet_vda5050_bridge'), 'config', 'bridge.yaml')
    except Exception:                                   # source tree / unit tests
        return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                            'config', 'bridge.yaml')


def load(path: str = None) -> BridgeConfig:
    with open(path or default_config_path()) as f:
        y = yaml.safe_load(f) or {}
    mq, vd, ros, to, li = (y.get(k) or {} for k in ('mqtt', 'vda5050', 'ros', 'timeouts', 'listener'))
    cfg = BridgeConfig(
        mqtt_host=str(mq.get('host', 'localhost')), mqtt_port=int(mq.get('port', 1883)),
        mqtt_client_id=str(mq.get('client_id', 'fms_vda5050_talker')),
        mqtt_keepalive_s=int(mq.get('keepalive_s', 5)),
        mqtt_username=str(mq.get('username') or ''), mqtt_password=str(mq.get('password') or ''),
        interface_name=str(vd.get('interface_name', INTERFACE_NAME)),
        version=str(vd.get('version', VDA_VERSION)), map_id=str(vd.get('map_id', 'L1')),
        ros_prefix=str(ros.get('prefix') or ''),
        heartbeat_topic=str(ros.get('heartbeat_topic', '/rmf_fleet_heartbeat')),
        order_accept_s=float(to.get('order_accept_s', 5.0)), cancel_s=float(to.get('cancel_s', 5.0)),
        action_s=float(to.get('action_s', 15.0)), link_stale_s=float(to.get('link_stale_s', 3.0)),
        robot_states_topic=str(ros.get('robot_states_topic', '/vda5050/robot_states')),
        strict_schema=bool(li.get('strict_schema', True)), stamp=str(li.get('stamp', 'receive')),
        amcl_pose_rate_hz=float(li.get('amcl_pose_rate_hz', 2.0)),
        missing_score_cov=float(li.get('missing_score_cov', 0.05)),
        publish_odom=bool(li.get('publish_odom', True)),
    )
    if cfg.stamp not in ('receive', 'robot'):
        raise ValueError(f"listener.stamp must be 'receive' or 'robot', got {cfg.stamp!r}")
    if cfg.ros_prefix and not cfg.ros_prefix.startswith('/'):
        raise ValueError(f"ros.prefix must start with '/', got {cfg.ros_prefix!r}")
    seen = set()
    for name, r in (y.get('robots') or {}).items():
        r = r or {}
        jack = r.get('jack')
        rc = RobotConfig(
            name=check_name(name, 'robot name'),
            manufacturer=check_name(str(r['manufacturer']), 'manufacturer'),
            serial_number=check_name(str(r.get('serial_number', name)), 'serial_number'),
            fleet=check_name(str(r['fleet']), 'fleet'),
            max_speed=_opt_float(r.get('max_speed')),
            allowed_deviation_xy=_opt_float(r.get('allowed_deviation_xy')),
            allowed_deviation_theta=_opt_float(r.get('allowed_deviation_theta')),
            jack=JackConfig(**jack) if isinstance(jack, dict) else (JackConfig() if jack else None),
            base_frame=str(r.get('base_frame') or f'{name}_base_footprint'),
            battery=_battery(name, r.get('battery')),
        )
        ident = (rc.manufacturer, rc.serial_number)
        if ident in seen:
            raise ValueError(f'duplicate VDA 5050 identity {ident}')
        seen.add(ident)
        cfg.robots[name] = rc
    if not cfg.robots:
        raise ValueError('config has no robots')
    return cfg


def _battery(name, b):
    if not b:
        return None
    bc = BatteryConfig(topic=str(b['topic']), type=str(b['type']), empty_v=float(b['empty_v']),
                       full_v=float(b['full_v']))
    if bc.type not in BATTERY_TYPES:
        raise ValueError(f'{name}: battery.type must be one of {BATTERY_TYPES}, got {bc.type!r}')
    if not bc.topic.startswith('/') or bc.full_v <= bc.empty_v:
        raise ValueError(f'{name}: battery.topic must be absolute and full_v > empty_v')
    return bc


def _opt_float(v):
    return None if v is None else float(v)
