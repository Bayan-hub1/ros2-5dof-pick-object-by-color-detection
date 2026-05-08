FROM ros:humble

RUN apt update && apt install -y \
    build-essential \
    cmake \
    libgazebo-dev \
    python3-colcon-common-extensions \
    python3-pip \
    git \
    vim \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
