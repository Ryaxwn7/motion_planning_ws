#!/usr/bin/env bash
set -eo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT_DIR/src/ros_motion_planning/scripts/env.sh"
unset ROS_HOSTNAME
exec python3 "$ROOT_DIR/scripts/robot_basic_menu.py"
