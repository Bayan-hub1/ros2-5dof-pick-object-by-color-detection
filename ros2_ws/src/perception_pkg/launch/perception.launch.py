from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="perception_pkg",
                executable="color_detector",
                output="screen",
            ),
            Node(
                package="perception_pkg",
                executable="depth_monitor",
                output="screen",
            ),
        ]
    )
