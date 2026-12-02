"""
ros2 launch rover_detection yolo.launch.py                 # laptop webcam
ros2 launch rover_detection yolo.launch.py camera:=zed     # ZED (run zed_wrapper separately)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera = LaunchConfiguration("camera")
    # Works on Humble: concatenates to <share>/config/<camera>.yaml
    params = [FindPackageShare("rover_detection"), "/config/", camera, ".yaml"]

    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="webcam",
                              description="webcam or zed (selects config/<camera>.yaml)"),
        DeclareLaunchArgument("video_device", default_value="/dev/video0"),

        # Webcam driver (only in webcam mode)
        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="webcam",
            parameters=[{"video_device": LaunchConfiguration("video_device"),
                         "image_size": [640, 480]}],
            condition=LaunchConfigurationEquals("camera", "webcam"),
        ),

        Node(
            package="rover_detection",
            executable="yolo_node",
            name="yolo_node",
            parameters=[params],
            output="screen",
        ),
    ])