FROM ros:humble

RUN apt update && apt install -y \
    ros-humble-cv-bridge \
    python3-opencv \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
