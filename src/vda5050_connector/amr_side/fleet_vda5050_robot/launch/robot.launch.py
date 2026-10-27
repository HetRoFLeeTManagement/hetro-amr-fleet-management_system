"""Robot side of the VDA 5050 link.  ros2 launch fleet_vda5050_robot robot.launch.py robot:=limo1"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _node(context):
    robot = LaunchConfiguration('robot').perform(context)
    cfg = LaunchConfiguration('config').perform(context) or os.path.join(
        get_package_share_directory('fleet_vda5050_robot'), 'config', f'{robot}.yaml')
    return [Node(package='fleet_vda5050_robot', executable='robot', name=f'vda5050_{robot}', output='screen',
                 emulate_tty=True, parameters=[{'config': cfg}])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('robot', description='limo1 | hiwonder1 | hiwonder2 | turtlebot1 | limo2'),
                              DeclareLaunchArgument('config', default_value=''), OpaqueFunction(function=_node)])
