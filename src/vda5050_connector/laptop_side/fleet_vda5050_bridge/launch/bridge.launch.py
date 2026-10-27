"""The whole laptop side: talker (RMF -> robots) + listener (robots -> RMF).

  ros2 launch fleet_vda5050_bridge bridge.launch.py [config:=/path/bridge.yaml] [ros_prefix:=/vda]

Run in a shell that sourced vda5050_connector/dds/env_localhost.sh (CycloneDDS on 127.0.0.1).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = [{'config': LaunchConfiguration('config'), 'ros_prefix': LaunchConfiguration('ros_prefix')}]
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='', description='bridge.yaml (empty = installed default)'),
        DeclareLaunchArgument('ros_prefix', default_value='__from_config__',
                              description='override ros.prefix of the config, e.g. /vda during the pilot'),
        Node(package='fleet_vda5050_bridge', executable='talker', name='vda5050_talker', output='screen',
             emulate_tty=True, parameters=params),
        Node(package='fleet_vda5050_bridge', executable='listener', name='vda5050_listener', output='screen',
             emulate_tty=True, parameters=params),
    ])
