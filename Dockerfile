FROM ros:noetic-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    git \
    wget \
    curl \
    nano \
    ca-certificates \
    python3-catkin-tools \
    ros-noetic-stage-ros \
    ros-noetic-rviz \
    ros-noetic-navigation \
    ros-noetic-amcl \
    ros-noetic-move-base \
    libopencv-dev \
    libyaml-cpp-dev \
    libgl1-mesa-glx \
    libgl1-mesa-dri \
    libglu1-mesa \
    mesa-utils \
    libx11-6 \
    libxrender1 \
    libxext6 \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /catkin_ws/src
WORKDIR /catkin_ws

CMD ["bash"]
