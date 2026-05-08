from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="decision_pkg",
                executable="decision_node",
                name="sorting_coordinator",
                parameters=[
                    PathJoinSubstitution(
                        [FindPackageShare("decision_pkg"), "config", "decision.yaml"]
                    )
                ],
                output="screen",
            )
        ]
    )
