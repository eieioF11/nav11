#!/usr/bin/env bash
set -e

ROS_DISTRO_NAME="${ROS_DISTRO:-jazzy}"
ROS_WS_DIR="${ROS_WS:-/ros2_ws}"

source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
if [ -f "${ROS_WS_DIR}/install/setup.bash" ]; then
  source "${ROS_WS_DIR}/install/setup.bash"
fi

exec "$@"
