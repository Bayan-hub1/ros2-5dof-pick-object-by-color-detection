FROM ros:humble

RUN apt update && apt install -y \
    ros-humble-franka-description \
    ros-humble-moveit \
    ros-humble-control-msgs \
    ros-humble-gazebo-msgs \
    ros-humble-robot-state-publisher \
    ros-humble-rviz2 \
    ros-humble-xacro \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

RUN ln -s /opt/ros/humble/share/franka_description/meshes/robot_arms/fer \
    /opt/ros/humble/share/franka_description/meshes/robot_arms/panda

WORKDIR /ros2_ws
