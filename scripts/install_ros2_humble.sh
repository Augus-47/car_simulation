#!/usr/bin/env bash

set -euo pipefail

if [[ ${EUID} -ne 0 ]]; then
  echo "请使用 sudo 运行：sudo bash scripts/install_ros2_humble.sh" >&2
  exit 1
fi

source /etc/os-release
if [[ ${ID:-} != "ubuntu" || ${VERSION_CODENAME:-} != "jammy" ]]; then
  echo "此脚本仅支持 Ubuntu 22.04 (jammy)，当前系统为 ${PRETTY_NAME:-unknown}。" >&2
  exit 1
fi

export DEBIAN_FRONTEND=noninteractive

apt-get update
apt-get install -y \
  ca-certificates \
  curl \
  gnupg \
  lsb-release \
  software-properties-common

add-apt-repository -y universe

install -d -m 0755 /usr/share/keyrings
curl -fsSL \
  --retry 5 \
  --retry-all-errors \
  --connect-timeout 15 \
  -H 'Accept: application/vnd.github.raw+json' \
  'https://api.github.com/repos/ros/rosdistro/contents/ros.key?ref=master' \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

architecture="$(dpkg --print-architecture)"
printf '%s\n' \
  "deb [arch=${architecture} signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
  > /etc/apt/sources.list.d/ros2.list

apt-get update
apt-get install -y \
  git \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-joint-state-publisher \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-teleop-twist-keyboard \
  ros-humble-xacro

if [[ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  if ! rosdep init; then
    echo
    echo "警告：rosdep 初始化失败，通常是 raw.githubusercontent.com 无法访问。" >&2
    echo "ROS 2 已安装；可先运行 scripts/setup_workspace.sh 编译本项目。" >&2
  fi
fi

echo
echo "ROS 2 Humble 系统依赖安装完成。"
