import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("arm_vision")
    default_layout = os.path.join(pkg_share, "config", "workcell_aruco_layout.yaml")
    default_hsv = os.path.join(pkg_share, "config", "hsv_thresholds.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("image_topic", default_value="/overhead_camera/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/overhead_camera/camera_info"),
        DeclareLaunchArgument("detected_topic", default_value="/detected_objects"),
        DeclareLaunchArgument("verification_topic", default_value="/workcell_verification"),
        DeclareLaunchArgument("baseline_service", default_value="/arm_vision/reset_bin_baseline"),
        DeclareLaunchArgument("debug_image_topic", default_value="/overhead_camera/debug_image"),
        DeclareLaunchArgument("layout_config", default_value=default_layout),
        DeclareLaunchArgument("hsv_config", default_value=default_hsv),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(
            package="arm_vision",
            executable="vision_detector_node",
            name="vision_detector_node",
            output="screen",
            parameters=[{
                "image_topic": LaunchConfiguration("image_topic"),
                "camera_info_topic": LaunchConfiguration("camera_info_topic"),
                "detected_topic": LaunchConfiguration("detected_topic"),
                "verification_topic": LaunchConfiguration("verification_topic"),
                "baseline_service": LaunchConfiguration("baseline_service"),
                "debug_image_topic": LaunchConfiguration("debug_image_topic"),
                "layout_config": LaunchConfiguration("layout_config"),
                "hsv_config": LaunchConfiguration("hsv_config"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }],
        ),
    ])
