from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

pkg_name = "camera_pkg"

def generate_launch_description():
    pkg_share = FindPackageShare(pkg_name).find(pkg_name)
    camera_config_file = PathJoinSubstitution([pkg_share, "config", "camera_info.yaml"])
    rviz_config_file = PathJoinSubstitution([pkg_share, "config", "rviz", "config.rviz"])

    return LaunchDescription([
        DeclareLaunchArgument(
            "run_detection", default_value="false",
            description="Start the ArUco exercise node after completing its TODOs",
        ),
        DeclareLaunchArgument(
            "run_rviz", default_value="true",
            description="Start RViz on a machine with a display",
        ),
        Node(
            package = "v4l2_camera",
            executable = "v4l2_camera_node",
            name = "camera",
            output = "screen",
            parameters = [camera_config_file],
        ),

        Node(
            package = "camera_pkg",
            executable = "aruco_detection",
            name = "aruco_detection",
            condition = IfCondition(LaunchConfiguration("run_detection")),
            output = "screen",
            parameters=[{
                "smoothing": True,
                "alpha": 0.1,
                "marker_length": 0.10,
            }]
        ),

        Node(
            package = "rviz2",
            executable = "rviz2",
            name = "rviz2",
            condition = IfCondition(LaunchConfiguration("run_rviz")),
            arguments = ["-d", rviz_config_file],
            output = "screen",
        ),
    ])
