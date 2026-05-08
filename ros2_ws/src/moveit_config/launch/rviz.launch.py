import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def load_yaml(package_name, relative_path):
    package_path = get_package_share_directory(package_name)
    absolute_path = os.path.join(package_path, relative_path)
    with open(absolute_path, "r", encoding="utf-8") as file:
        return yaml.safe_load(file)


def generate_launch_description():
    description_pkg = FindPackageShare("robot_description")
    moveit_pkg = FindPackageShare("moveit_config")

    robot_description = {
        "robot_description": ParameterValue(
            Command(
                [
                    "xacro ",
                    PathJoinSubstitution(
                        [description_pkg, "urdf", "five_dof_arm.urdf.xacro"]
                    ),
                ]
            ),
            value_type=str,
        )
    }
    semantic_path = PathJoinSubstitution(
        [moveit_pkg, "config", "five_dof_arm.srdf"]
    )
    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            Command(["cat ", semantic_path]),
            value_type=str,
        )
    }
    robot_description_kinematics = {
        "robot_description_kinematics": load_yaml(
            "moveit_config", "config/kinematics.yaml"
        )
    }
    rviz_config = PathJoinSubstitution([moveit_pkg, "config", "moveit.rviz"])

    return LaunchDescription(
        [
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=[
                    "-d",
                    rviz_config,
                    "--ros-args",
                    "--log-level",
                    "moveit_ros_visualization.motion_planning_frame:=fatal",
                    "--log-level",
                    "moveit_ros.planning_scene_monitor.planning_scene_monitor:=warn",
                ],
                parameters=[
                    robot_description,
                    robot_description_semantic,
                    robot_description_kinematics,
                ],
                output="screen",
            )
        ]
    )
