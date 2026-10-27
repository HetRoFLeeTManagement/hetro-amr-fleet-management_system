import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import PushRosNamespace
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, OpaqueFunction, TimerAction

def launch_setup(context):
    compiled = os.environ.get("need_compile", "False")
    if compiled == "True":
        navigation_package_path = get_package_share_directory("hiwonder_navigation")
    else:
        navigation_package_path = "/home/ros2_hiwonder/install/hiwonder_navigation/share/hiwonder_navigation"

    sim = LaunchConfiguration("sim", default="false").perform(context)
    map_name = LaunchConfiguration("map", default=os.path.join(navigation_package_path, "maps", "caarlab_hall_edited.yaml")).perform(context)
    namespace_str = LaunchConfiguration("namespace", default="hiwonder2").perform(context).strip("/")
    use_teb = LaunchConfiguration("use_teb", default="false").perform(context)
    controller = LaunchConfiguration("controller", default="mppi").perform(context)

    use_namespace = "false" if namespace_str in ["", "/"] else "true"
    ns = "" if use_namespace == "false" else namespace_str
    use_sim_time = "true" if sim == "true" else "false"
    
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(navigation_package_path, "launch/include/bringup.launch.py")),
        launch_arguments={
            "map": map_name,
            "use_sim_time": use_sim_time,
            "use_namespace": use_namespace,
            "namespace": ns,
            "use_teb": use_teb,
            "controller": controller,
        }.items(),
    )

    if use_namespace == "true":
        group = GroupAction(actions=[
            PushRosNamespace(ns),
            TimerAction(period=2.0, actions=[navigation_launch])
        ])
        return [group]
    else:
        return [
            TimerAction(period=2.0, actions=[navigation_launch])
        ]

def generate_launch_description():
    compiled = os.environ.get("need_compile", "False")
    if compiled == "True":
        from ament_index_python.packages import get_package_share_directory
        navigation_package_path = get_package_share_directory("hiwonder_navigation")
    else:
        navigation_package_path = "/home/ros2_hiwonder/install/hiwonder_navigation/share/hiwonder_navigation"
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="hiwonder2", description="Namespace to prefix Nav2 topics"),
        DeclareLaunchArgument("map", default_value=os.path.join(navigation_package_path, "maps", "caarlab_hall_edited.yaml"), description="Map file name"),
        DeclareLaunchArgument("sim", default_value="false", description="Use simulation time"),
        DeclareLaunchArgument("use_teb", default_value="false", description="Legacy: true forces TEB regardless of controller"),
        DeclareLaunchArgument("controller", default_value="mppi", description="Local controller: mppi (default), dwb or teb. Selects config/nav2_controller_<name>.yaml"),
        OpaqueFunction(function=launch_setup)
    ])

if __name__ == "__main__":
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
