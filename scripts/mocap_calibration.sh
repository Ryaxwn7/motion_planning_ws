#!/usr/bin/env bash
set -eo pipefail
mocap_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mocap_args=("$@")
set --
source "$mocap_root/src/ros_motion_planning/scripts/env.sh"
unset ROS_HOSTNAME
exec python3 "$mocap_root/scripts/mocap_calibration.py" "${mocap_args[@]}"
