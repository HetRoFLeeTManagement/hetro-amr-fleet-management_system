"""apriltag_test.launch.py - limo2: Dabai DC1 colour camera -> GPU rectify -> GPU AprilTag (Isaac ROS 3.2).

All three run as components in ONE container so images stay in GPU memory (NITROS, zero copy).
    ros2 launch ~/apriltag_test/apriltag_test.launch.py                 # defaults: tag36h11, 4.3 cm
    ros2 launch ~/apriltag_test/apriltag_test.launch.py tag_size:=0.10 tag_family:=tag36h11
Topics (namespace /limo2/camera): image_raw, camera_info, image_rect, camera_info_rect,
/limo2/tag_detections (isaac_ros_apriltag_interfaces/AprilTagDetectionArray) and /tf
(frame "tag36h11:<id>" relative to limo2_camera_optical_frame).
Needs a Zenoh router on limo2 (the robot stack's, or `ros2 run rmw_zenoh_cpp rmw_zenohd`).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

NS = '/limo2/camera'
W, H = 1280, 720


def generate_launch_description():
    size = LaunchConfiguration('tag_size')
    family = LaunchConfiguration('tag_family')
    camera = ComposableNode(
        package='usb_cam', plugin='usb_cam::UsbCamNode', name='usb_cam', namespace=NS,
        parameters=[{
            'video_device': '/dev/video0', 'image_width': W, 'image_height': H,
            'pixel_format': 'mjpeg2rgb', 'framerate': 30.0,
            'camera_name': 'dabai_dc1', 'frame_id': 'limo2_camera_optical_frame',
            'camera_info_url': 'file:///home/agilex/.ros/camera_info/dabai_dc1.yaml',
        }])
    rectify = ComposableNode(
        package='isaac_ros_image_proc', plugin='nvidia::isaac_ros::image_proc::RectifyNode',
        name='rectify', namespace=NS,
        parameters=[{'output_width': W, 'output_height': H}])   # default height is 800 - must match
    apriltag = ComposableNode(
        package='isaac_ros_apriltag', plugin='nvidia::isaac_ros::apriltag::AprilTagNode',
        name='apriltag', namespace=NS,
        parameters=[{'size': size, 'tag_family': family, 'max_tags': 8}],
        remappings=[('image', 'image_rect'), ('camera_info', 'camera_info_rect'),
                    ('tag_detections', '/limo2/tag_detections'),
                    ('tf', '/tf')])                              # relative 'tf' would become /limo2/camera/tf
    return LaunchDescription([
        DeclareLaunchArgument('tag_size', default_value='0.043', description='black square edge, metres'),
        DeclareLaunchArgument('tag_family', default_value='tag36h11'),
        ComposableNodeContainer(
            name='apriltag_container', namespace='', package='rclcpp_components',
            executable='component_container_mt', output='screen',
            composable_node_descriptions=[camera, rectify, apriltag]),
    ])
