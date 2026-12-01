#!/usr/bin/env bash
# Create a separate host-side profile and parameter set for one worm vehicle.
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ID="${1:-}"
if [[ ! "$ID" =~ ^[2-6]$ ]]; then
  echo 'Usage: scripts/new_worm_profile.sh {2|3|4|5|6}' >&2
  exit 2
fi

target_profile="$ROOT_DIR/config/portable_robot.worm${ID}.conf"
target_config="$ROOT_DIR/config/worm_robot_${ID}"
[[ ! -e "$target_profile" && ! -e "$target_config" ]] || {
  echo "Profile or config already exists for robot_${ID}; no overwrite" >&2
  exit 2
}

mkdir "$target_config"
cp "$ROOT_DIR"/config/worm_robot_1/*.yaml "$target_config/"
sed \
  -e "s/ROBOT_ID=1/ROBOT_ID=${ID}/" \
  -e "s/worm_robot_1/worm_robot_${ID}/g" \
  -e "s/robot_1/robot_${ID}/g" \
  -e "s/wheeltec@192\.168\.1\.141/robot_${ID} vehicle/g" \
  "$ROOT_DIR/config/portable_robot.worm1.conf" > "$target_profile"

echo "Created $target_profile and $target_config"
echo 'Measure this vehicle and check its actual scan, TF, odometry, command type and footprint before motion.'
