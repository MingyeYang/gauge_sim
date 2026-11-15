#!/usr/bin/env bash
# One-time installation of everything gauge_sim needs (Ubuntu 24.04 + ROS 2 Jazzy).
set -e
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-tf2-ros \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-rviz2 \
  python3-colcon-common-extensions \
  python3-yaml \
  python3-matplotlib \
  python3-pil \
  mesa-utils htop
echo "dependencies installed"
