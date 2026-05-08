FROM ros:humble

RUN apt update && apt install -y \
    ros-humble-franka-description \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-robot-state-publisher \
    ros-humble-rqt-image-view \
    ros-humble-rviz2 \
    ros-humble-xacro \
    ros-humble-cv-bridge \
    python3-opencv \
    python3-colcon-common-extensions \
    xauth \
    xvfb \
    && rm -rf /var/lib/apt/lists/*

RUN ln -s /opt/ros/humble/share/franka_description/meshes/robot_arms/fer \
    /opt/ros/humble/share/franka_description/meshes/robot_arms/panda

WORKDIR /ros2_ws
