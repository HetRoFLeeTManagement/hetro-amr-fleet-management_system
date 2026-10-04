#!/usr/bin/env python3
# limo_rmf_bringup.launch.py — ONE launch per robot container (ROS2 Humble).
# driver + LiDAR + prefixed TFs + localization + Nav2 + RMF watchdog.
#
# LIDAR SELECTION [FIX-5]: our limo_1 carries a retrofitted YDLIDAR TG30
# (TOF, 30 m, 20 kHz, 512000 baud); a stock Limo Pro ships the EAI T-mini
# Pro (12 m, 115200 baud, single-channel). Select per robot:
#     lidar_model:=tg30   (retrofit — DEFAULT, matches our mapping setup:
#                          8 Hz scan -> ~2500 pts/rev)
#     lidar_model:=tmini  (stock unit)
import os
import launch
from launch.actions import DeclareLaunchArgument, GroupAction, \
    IncludeLaunchDescription, ExecuteProcess
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import PushRosNamespace, Node, LifecycleNode
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    ns = LaunchConfiguration('namespace')

    limo_base = Node(
        package='limo_base', executable='limo_base', name='limo_base_node',
        output='screen', emulate_tty=True,
        parameters=[{
            'port_name': LaunchConfiguration('port_name'),
            'odom_frame': [ns, '/odom'],
            'base_frame': [ns, '/base_link'],
            'pub_odom_tf': True,
            'use_mcnamu': False,
            'control_rate': 50,
        }],
        remappings=[('/cmd_vel', 'cmd_vel'), ('/odom', 'odom'),
                    ('/imu', 'imu'), ('/limo_status', 'limo_status')])

    # --- TG30 (retrofit) --------------------------------------- [FIX-5]
    ydlidar_tg30 = LifecycleNode(
        package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node', namespace='',
        output='screen', emulate_tty=True,
        condition=LaunchConfigurationEquals('lidar_model', 'tg30'),
        parameters=[{
            'port': '/dev/ydlidar',
            'frame_id': [ns, '/laser_frame'],
            'ignore_array': '',
            'baudrate': 512000,          # TG series
            'lidar_type': 1,             # TYPE_TOF
            'device_type': 0,
            'sample_rate': 20,           # 20 kHz -> 2500 pts/rev @ 8 Hz
            'abnormal_check_count': 4,
            'fixed_resolution': True,
            'reversion': True,
            'inverted': True,
            'auto_reconnect': True,
            'isSingleChannel': False,    # TG30 is dual-channel
            'intensity': False,
            'support_motor_dtr': False,
            'angle_max': 180.0,
            'angle_min': -180.0,
            'range_max': 30.0,
            'range_min': 0.05,
            'frequency': 8.0,            # our tuned mapping/localization rate
            'invalid_range_is_inf': False,
        }])

    # --- T-mini Pro (stock) ------------------------------------
    ydlidar_tmini = LifecycleNode(
        package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node', namespace='',
        output='screen', emulate_tty=True,
        condition=LaunchConfigurationEquals('lidar_model', 'tmini'),
        parameters=[{
            'port': '/dev/ydlidar',
            'frame_id': [ns, '/laser_frame'],
            'ignore_array': '',
            'baudrate': 230400,
            'lidar_type': 1,
            'device_type': 0,
            'sample_rate': 4,
            'abnormal_check_count': 4,
            'fixed_resolution': True,
            'reversion': True,
            'inverted': True,
            'auto_reconnect': True,
            'isSingleChannel': True,
            'intensity': False,
            'support_motor_dtr': False,
            'angle_max': 180.0,
            'angle_min': -180.0,
            'range_max': 12.0,
            'range_min': 0.01,
            'frequency': 8.0,
            'invalid_range_is_inf': False,
        }])

    tf_laser = Node(package='tf2_ros', executable='static_transform_publisher',
                    name='static_tf_laser',
                    arguments=['0', '0', '0.02', '0', '0', '0',
                               [ns, '/base_link'], [ns, '/laser_frame']])
    tf_imu = Node(package='tf2_ros', executable='static_transform_publisher',
                  name='static_tf_imu',
                  arguments=['0', '0', '0', '0', '0', '0',
                             [ns, '/base_link'], [ns, '/imu_link']])

    watchdog = ExecuteProcess(
        cmd=['python3', '/opt/limo_rmf/rmf_watchdog.py',
             '--ros-args', '-r', ['__ns:=/', ns]],
        output='screen')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('limo_bringup'),
            'launch', 'limo_localization.launch.py')),
        launch_arguments={
            'namespace': ns,
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'use_remappings': 'True',
        }.items())

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'),
            'launch', 'navigation_launch.py')),
        launch_arguments={
            'namespace': ns,
            'params_file': LaunchConfiguration('params_file'),
            'autostart': 'True',
            'use_sim_time': 'False',
            'use_composition': 'False',
        }.items())

    return launch.LaunchDescription([
        DeclareLaunchArgument('namespace'),
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('port_name', default_value='ttyTHS1'),
        DeclareLaunchArgument('lidar_model', default_value='tg30'),
        GroupAction([PushRosNamespace(ns),
                     limo_base, ydlidar_tg30, ydlidar_tmini,
                     tf_laser, tf_imu]),
        watchdog,
        localization,
        navigation,
    ])
