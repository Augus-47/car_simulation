#!/usr/bin/env bash

set -euo pipefail

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "未找到 /opt/ros/humble/setup.bash，请先运行：" >&2
  echo "  sudo bash ${workspace_dir}/scripts/install_ros2_humble.sh" >&2
  exit 1
fi

source /opt/ros/humble/setup.bash

if [[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  if rosdep update; then
    rosdep install \
      --from-paths "${workspace_dir}/src" \
      --ignore-src \
      --rosdistro humble \
      --as-root pip:false \
      -r -y
  else
    echo "警告：rosdep update 失败，将使用已经安装的项目依赖继续编译。" >&2
  fi
else
  echo "警告：rosdep 尚未初始化，将使用已经安装的项目依赖继续编译。" >&2
fi

cd "${workspace_dir}"
colcon build --symlink-install

echo
echo "工作区已编译。当前终端请执行："
echo "  source /opt/ros/humble/setup.bash"
echo "  source ${workspace_dir}/install/setup.bash"
