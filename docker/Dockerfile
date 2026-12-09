FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    software-properties-common \
    libgl1-mesa-dri \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-teleop-twist-keyboard \
    mesa-utils \
    libxml2-utils \
    python3-numpy \
    python3-pil \
    python3-scipy \
    python3-skimage \
    nano \
  && add-apt-repository -y ppa:kisak/turtle \
  && apt-get update && apt-get dist-upgrade -y \
  && rm -rf /var/lib/apt/lists/*

# Folder HOME yang bisa ditulis siapa saja (container jalan sebagai pengguna biasa)
RUN mkdir -p /home/dev && chmod 777 /home/dev
ENV HOME=/home/dev

# Supaya simulasi satu orang tidak "terdengar" oleh laptop lain di jaringan yang sama
ENV ROS_LOCALHOST_ONLY=1

WORKDIR /ws
