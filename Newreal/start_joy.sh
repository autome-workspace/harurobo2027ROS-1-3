#!/usr/bin/env bash
# PS4 コントローラー (/joy) を単体で起動するスクリプト
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=53
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

exec ros2 run joy game_controller_node --ros-args \
  -r __node:=game_controller \
  --params-file "${SCRIPT_DIR}/stage_a.yaml" \
  "$@"
