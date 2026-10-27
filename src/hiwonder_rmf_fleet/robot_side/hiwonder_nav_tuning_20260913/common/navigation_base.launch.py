import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchService
from launch import LaunchDescription
from launch_ros.actions import LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, OpaqueFunction
from nav2_common.launch import ReplaceString

def launch_setup(context):
    # Get the launch directory
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        navigation_package_path = get_package_share_directory('hiwonder_navigation')
    else:
        navigation_package_path = '/home/ros2_hiwonder/install/hiwonder_navigation/share/hiwonder_navigation'

    use_namespace = LaunchConfiguration('use_namespace').perform(context)
    use_teb = LaunchConfiguration('use_teb', default='false').perform(context)
    controller = LaunchConfiguration('controller', default='mppi').perform(context)
    nav2_controller_file = LaunchConfiguration('nav2_controller_param')
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    container_name = LaunchConfiguration('container_name')
    container_name_full = ('/', namespace, '/', container_name)

    lifecycle_nodes = ['controller_server',
                       'smoother_server',
                       'planner_server',
                       'behavior_server',
                       'bt_navigator',
                       'waypoint_follower',
                       'velocity_smoother']

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    # 2026-09-14: was [('/tf','tf'), ('/tf_static','tf_static')] (nav2_bringup
    # multi-robot template). AMCL, the EKF and robot_state_publisher all publish
    # on the GLOBAL /tf (localization.launch.py and bringup.launch.py remap the
    # other way) and the tree is already frame-prefixed (hiwonderN_*). Every
    # Nav2 server but one gets TF through a helper node that ignores per-node
    # remaps, so they listened on /tf regardless; bt_navigator builds its
    # listener on itself, followed the remap to /hiwonderN/tf (0 publishers)
    # and never saw a transform: 600+ "No Transform available ... map does
    # not exist" per goal, "Begin navigating from (0.00, 0.00)", and a BT tick
    # that blocked 0.1 s every cycle.
    remappings = [('tf', '/tf'),
                  ('tf_static', '/tf_static')]

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(navigation_package_path, 'config/nav2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack')

    declare_container_name_cmd = DeclareLaunchArgument(
        'container_name', default_value='nav2_container',
        description='the name of conatiner that nodes will load in if use composition')

    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace', default_value='false')

    declare_use_teb_cmd = DeclareLaunchArgument(
        'use_teb', default_value='true')
    declare_controller_cmd = DeclareLaunchArgument(
        'controller', default_value='mppi',
        description='mppi | dwb | teb -> config/nav2_controller_<name>.yaml')

    # Controller selection (2026-09-13): mppi is the default. The legacy
    # use_teb:=true still forces TEB. dwb remains available for rollback:
    #   ros2 launch hiwonder_navigation navigation.launch.py controller:=dwb
    if use_teb == 'true':
        controller = 'teb'
    if controller not in ('mppi', 'dwb', 'teb'):
        raise RuntimeError(f"controller must be mppi, dwb or teb, got '{controller}'")
    controller_param_file = os.path.join(navigation_package_path, f'config/nav2_controller_{controller}.yaml')

    # This file is loaded straight into controller_server and so bypasses the
    # ReplaceString in bringup.launch.py. Without the same substitution its node
    # keys stop matching as soon as the namespace changes, and controller_server
    # silently starts with zero parameters.
    namespace_str = LaunchConfiguration('namespace').perform(context)
    frame_prefix_str = (namespace_str + '_') if use_namespace == 'true' else ''
    controller_param = ReplaceString(
        source_file=controller_param_file,
        replacements={'FRAME_PREFIX': frame_prefix_str, 'NS_PREFIX': namespace_str})


    load_composable_nodes = LoadComposableNodes(
        target_container=container_name_full,
        composable_node_descriptions=[
            ComposableNode(
                package='nav2_controller',
                plugin='nav2_controller::ControllerServer',
                name='controller_server', namespace=namespace,
                parameters=[controller_param],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
            ComposableNode(
                package='nav2_smoother',
                plugin='nav2_smoother::SmootherServer',
                name='smoother_server', namespace=namespace,
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_planner',
                plugin='nav2_planner::PlannerServer',
                name='planner_server', namespace=namespace,
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_behaviors',
                plugin='behavior_server::BehaviorServer',
                name='behavior_server', namespace=namespace,
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_bt_navigator',
                plugin='nav2_bt_navigator::BtNavigator',
                name='bt_navigator', namespace=namespace,
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_waypoint_follower',
                plugin='nav2_waypoint_follower::WaypointFollower',
                name='waypoint_follower', namespace=namespace,
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_velocity_smoother',
                plugin='nav2_velocity_smoother::VelocitySmoother',
                name='velocity_smoother', namespace=namespace,
                parameters=[params_file],
                remappings=remappings +
                           [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
            ComposableNode(
                package='nav2_lifecycle_manager',
                plugin='nav2_lifecycle_manager::LifecycleManager',
                name='lifecycle_manager_navigation', namespace=namespace,
                parameters=[{'use_sim_time': use_sim_time,
                             'autostart': autostart,
                             'node_names': lifecycle_nodes}]),
        ],
    )

    return [stdout_linebuf_envvar,
            declare_namespace_cmd,
            declare_use_namespace_cmd,
            declare_use_sim_time_cmd,
            declare_params_file_cmd,
            declare_autostart_cmd,
            declare_container_name_cmd,
            declare_use_teb_cmd,
            declare_controller_cmd,
            load_composable_nodes]

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function = launch_setup)
    ])

if __name__ == '__main__':
    # 创建一个LaunchDescription对象(create a LaunchDescription object)
    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
