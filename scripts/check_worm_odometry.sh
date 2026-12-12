#!/usr/bin/env bash
set -eo pipefail
odom_check_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
odom_check_args=("$@")
set --
source "$odom_check_root/src/ros_motion_planning/scripts/env.sh"
exec python3 "$odom_check_root/scripts/check_worm_odometry.py" "${odom_check_args[@]}"
