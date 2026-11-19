#!/usr/bin/env bash

WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [[ -f "${WORKSPACE_ROOT}/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${WORKSPACE_ROOT}/install/setup.bash"
fi

set -u

PASS_COUNT=0
FAIL_COUNT=0
SKIP_COUNT=0

pass() {
  printf '[PASS] %s\n' "$1"
  PASS_COUNT=$((PASS_COUNT + 1))
}

fail() {
  printf '[FAIL] %s\n' "$1"
  FAIL_COUNT=$((FAIL_COUNT + 1))
}

skip() {
  printf '[SKIP] %s\n' "$1"
  SKIP_COUNT=$((SKIP_COUNT + 1))
}

node_exists() {
  ros2 node list 2>/dev/null | grep -Fqx "$1"
}

check_node() {
  local node="$1"
  if node_exists "$node"; then
    pass "node ${node}"
  else
    fail "node ${node} is missing"
  fi
}

check_topic() {
  local topic="$1"
  local timeout_seconds="${2:-5}"
  local info

  info="$(ros2 topic info "$topic" 2>/dev/null || true)"
  if ! grep -Eq 'Publisher count: [1-9][0-9]*' <<<"${info}"; then
    fail "topic ${topic} has no publisher"
    return
  fi

  if timeout "${timeout_seconds}" ros2 topic echo "$topic" --once >/dev/null 2>&1; then
    pass "topic ${topic} publishes data"
  else
    fail "topic ${topic} published no message in ${timeout_seconds}s"
  fi
}

check_tf() {
  local parent="$1"
  local child="$2"

  if timeout 5 stdbuf -oL -eL ros2 run tf2_ros tf2_echo \
    "$parent" "$child" 2>&1 | grep -q 'Translation:'; then
    pass "TF ${parent} -> ${child}"
  else
    fail "TF ${parent} -> ${child} is unavailable"
  fi
}

check_lifecycle() {
  local node="$1"
  local state

  if ! node_exists "$node"; then
    skip "Nav2 lifecycle ${node} (node is not running)"
    return
  fi

  state="$(ros2 lifecycle get "$node" 2>/dev/null || true)"
  if grep -q 'active' <<<"${state}"; then
    pass "Nav2 lifecycle ${node} is active"
  else
    fail "Nav2 lifecycle ${node} is not active: ${state:-unknown}"
  fi
}

check_controllers() {
  local response
  local controller

  response="$(timeout 5 ros2 service call \
    /controller_manager/list_controllers \
    controller_manager_msgs/srv/ListControllers '{}' 2>/dev/null || true)"

  for controller in joint_state_broadcaster diff_drive_controller steering_controller; do
    if grep -q "name='${controller}', state='active'" <<<"${response}"; then
      pass "controller ${controller} is active"
    else
      fail "controller ${controller} is not active"
    fi
  done
}

if ! command -v ros2 >/dev/null 2>&1; then
  printf '[ERROR] ros2 was not found. Source ROS 2 Humble first.\n' >&2
  exit 2
fi

printf 'C305 simulation health check\n'
printf 'Workspace: %s\n\n' "${WORKSPACE_ROOT}"

check_node /gazebo
check_node /robot_state_publisher
check_node /controller_manager
check_node /cmd_vel_to_ackermann
check_controllers

for topic in \
  /clock \
  /joint_states \
  /odom \
  /scan \
  /rslidar_points \
  /imu \
  /camera_front/image_raw \
  /camera_left/image_raw \
  /camera_rear/image_raw \
  /camera_right/image_raw \
  /vehicle_info; do
  check_topic "$topic" 6
done

for frame in \
  wheel_front_left_link \
  wheel_front_right_link \
  wheel_rear_left_link \
  wheel_rear_right_link \
  rslidar \
  imu_link \
  camera_front_optical_frame; do
  check_tf base_link "$frame"
done

check_tf odom base_link

for node in \
  /amcl \
  /controller_server \
  /planner_server \
  /bt_navigator \
  /behavior_server \
  /waypoint_follower; do
  check_lifecycle "$node"
done

if node_exists /amcl; then
  check_tf map odom
  check_topic /map 5
  check_topic /amcl_pose 5
else
  skip 'AMCL map -> odom, /map and /amcl_pose checks'
fi

printf '\nResult: %d PASS, %d FAIL, %d SKIP\n' \
  "${PASS_COUNT}" "${FAIL_COUNT}" "${SKIP_COUNT}"

if ((FAIL_COUNT > 0)); then
  exit 1
fi
