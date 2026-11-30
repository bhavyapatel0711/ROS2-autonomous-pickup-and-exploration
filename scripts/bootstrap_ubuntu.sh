#!/usr/bin/env bash
set -euo pipefail
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo 'Install ROS 2 Jazzy on Ubuntu 24.04 first.' >&2
  exit 1
fi
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-image \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-robot-localization \
  ros-jazzy-cv-bridge \
  ros-jazzy-topic-tools \
  ros-jazzy-rviz2 \
  ros-jazzy-xacro \
  python3-opencv \
  python3-numpy
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update
source /opt/ros/jazzy/setup.bash
cd "$repo"
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
echo 'Build complete. Run: source scripts/env.sh'
