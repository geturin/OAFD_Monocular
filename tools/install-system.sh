#!/usr/bin/env bash
# Run as root on Ubuntu 20.04 with ROS Noetic ros-base already installed.
set -euo pipefail
test -f /opt/ros/noetic/setup.bash || { echo 'ROS Noetic ros-core or ros-base is required' >&2; exit 1; }
export DEBIAN_FRONTEND=noninteractive
apt-get -o Acquire::Retries=4 update
apt-get -o Acquire::Retries=4 install -y --no-install-recommends \
    ros-noetic-ros-base build-essential cmake curl ca-certificates unzip libeigen3-dev libopencv-dev \
    libglew-dev libssl-dev libboost-serialization-dev libpcl-dev \
    libgazebo11-dev gazebo11 ros-noetic-gazebo-ros ros-noetic-gazebo-plugins \
    ros-noetic-cv-bridge ros-noetic-tf2-ros ros-noetic-tf ros-noetic-pcl-conversions \
    ros-noetic-rviz python3-pip python3-numpy python3-opencv python3-yaml \
    python3-pil xvfb xauth libgl1-mesa-dri
# The distro provides OpenCV, NumPy and Pillow. Do not install a second cv2 over cv_bridge.
python3 -m pip install --no-deps --only-binary=:all: djitellopy==2.5.0 av==12.3.0
