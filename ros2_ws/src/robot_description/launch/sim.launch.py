from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os
import xacro
from xml.dom import Node as DomNode


def _remove_xml_comments(node):
    for child in list(node.childNodes):
        if child.nodeType == DomNode.COMMENT_NODE:
            node.removeChild(child)
            child.unlink()
        else:
            _remove_xml_comments(child)


def generate_launch_description():
    description_pkg = FindPackageShare("robot_description")
    world = LaunchConfiguration("world")
    gui = LaunchConfiguration("gui")
    use_rviz = LaunchConfiguration("use_rviz")
    show_camera_view = LaunchConfiguration("show_camera_view")
    camera_image_topic = LaunchConfiguration("camera_image_topic")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_yaw = LaunchConfiguration("spawn_yaw")

    xacro_file = os.path.join(
        get_package_share_directory("robot_description"),
        "urdf",
        "five_dof_arm.urdf.xacro",
    )
    robot_description_doc = xacro.process_file(xacro_file)
    _remove_xml_comments(robot_description_doc)
    robot_description_xml = (
        robot_description_doc.documentElement.toxml()
        .replace("\n", "")
        .replace("\t", "")
    )
    robot_description = ParameterValue(robot_description_xml, value_type=str)

    gzserver = ExecuteProcess(
        cmd=[
            "gzserver",
            "--verbose",
            "-s",
            "libgazebo_ros_init.so",
            "-s",
            "libgazebo_ros_factory.so",
            "-s",
            "libgazebo_ros_force_system.so",
            world,
        ],
        output="screen",
    )

    gzclient = ExecuteProcess(
        cmd=["gzclient"],
        condition=IfCondition(gui),
        output="screen",
    )

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            arguments=[
                "-entity",
                "panda_sorter",
                "-topic",
                "robot_description",
                "-x",
                spawn_x,
                "-y",
                spawn_y,
                "-z",
                spawn_z,
                "-Y",
                spawn_yaw,
            ],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager",
                "/controller_manager",
                "--param-file",
                PathJoinSubstitution([description_pkg, "config", "ros2_controllers.yaml"]),
            ],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "arm_controller",
                "--controller-manager",
                "/controller_manager",
                "--param-file",
                PathJoinSubstitution([description_pkg, "config", "ros2_controllers.yaml"]),
            ],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "gripper_controller",
                "--controller-manager",
                "/controller_manager",
                "--param-file",
                PathJoinSubstitution([description_pkg, "config", "ros2_controllers.yaml"]),
            ],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=[
                "-d",
                PathJoinSubstitution([description_pkg, "rviz", "robot.rviz"]),
            ],
            condition=IfCondition(use_rviz),
            output="screen",
        ),
        TimerAction(
            period=6.0,
            actions=[
                Node(
                    package="moveit_config",
                    executable="motion_executor",
                    output="screen",
                )
            ],
        ),
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package="perception_pkg",
                    executable="color_detector",
                    output="screen",
                )
            ],
        ),
        TimerAction(
            period=7.2,
            actions=[
                Node(
                    package="perception_pkg",
                    executable="depth_monitor",
                    output="screen",
                )
            ],
        ),
        TimerAction(
            period=8.0,
            actions=[
                Node(
                    package="decision_pkg",
                    executable="decision_node",
                    output="screen",
                )
            ],
        ),
        TimerAction(
            period=4.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        "ros2",
                        "run",
                        "rqt_image_view",
                        "rqt_image_view",
                        camera_image_topic,
                    ],
                    condition=IfCondition(show_camera_view),
                    output="screen",
                )
            ],
        ),
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=PathJoinSubstitution(
                    [description_pkg, "worlds", "pick_place.world"]
                ),
            ),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("show_camera_view", default_value="true"),
            DeclareLaunchArgument(
                "camera_image_topic",
                default_value="/camera/sorting_camera/image_raw",
            ),
            DeclareLaunchArgument("spawn_x", default_value="0.0"),
            DeclareLaunchArgument("spawn_y", default_value="0.0"),
            DeclareLaunchArgument("spawn_z", default_value="0.0"),
            DeclareLaunchArgument("spawn_yaw", default_value="3.14159"),
            gzserver,
            gzclient,
            *nodes,
        ]
    )
