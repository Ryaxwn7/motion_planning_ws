#!/usr/bin/env bash
set -eo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
calibration_args=("$@")
set --
source "$ROOT_DIR/src/ros_motion_planning/scripts/env.sh"
unset ROS_HOSTNAME
if [[ -z "${ROS_MASTER_URI:-}" || -z "${ROS_IP:-}" ]]; then
  calibration_target="$(python3 "$ROOT_DIR/scripts/worm_address.py" 1)"
  calibration_ip="$(ip route get "$calibration_target" | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}')"
  export ROS_MASTER_URI="${ROS_MASTER_URI:-http://${calibration_ip}:11311}"
  export ROS_IP="${ROS_IP:-$calibration_ip}"
fi
exec python3 "$ROOT_DIR/scripts/calibrate_worm_odom.py" "${calibration_args[@]}"
