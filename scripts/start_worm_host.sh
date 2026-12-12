#!/usr/bin/env bash
# Six-vehicle host entrypoint; requires a confirmed shared map.
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-}"
MAP_INPUT="${2:-}"

if [[ "$MODE" != check && "$MODE" != launch || -z "$MAP_INPUT" ]]; then
  echo 'Usage: scripts/start_worm_host.sh {check|launch} /absolute/path/to/shared_map.yaml' >&2
  exit 2
fi
[[ -f "$MAP_INPUT" ]] || { echo "Map YAML missing: $MAP_INPUT" >&2; exit 2; }
MAP_FILE="$(realpath "$MAP_INPUT")"

python3 - "$MAP_FILE" <<'PY'
import os
import sys
import yaml

path = sys.argv[1]
with open(path, encoding="utf-8") as stream:
    config = yaml.safe_load(stream)
if not isinstance(config, dict) or not isinstance(config.get("image"), str):
    raise SystemExit("Map YAML needs an image field")
image = config["image"]
if not os.path.isabs(image):
    image = os.path.join(os.path.dirname(path), image)
if not os.path.isfile(image):
    raise SystemExit("Map image missing: " + image)
print("[start_worm_host] Map YAML and image exist:", path)
PY

source "$ROOT_DIR/src/ros_motion_planning/scripts/env.sh"
gather_config="$ROOT_DIR/config/worm_fleet/gather_param.yaml"
host_config="$ROOT_DIR/config/host_start.worm.conf"
host_args=(
  "config:=$host_config"
  "map_file:=$MAP_FILE"
  'robot_ids:=[1,2,3,4,5,6]'
  'robot_namespace_prefix:=robot_'
  'robot_detect_topic_suffix:=/odom'
  'robot_odom_topic_suffix:=/odom'
  'r_avoid:=0.80'
  "gather_config:=$gather_config"
  'auto_start_gather:=false'
  'ros_ip:=192.168.1.100'
)

if [[ "$MODE" == check ]]; then
  roslaunch --nodes turn_on_wheeltec_robot shape_assembly_host.launch \
    'agent_number:=6' "${host_args[@]:2:6}"
  echo '[start_worm_host] Six-vehicle host launch graph OK'
else
  "$ROOT_DIR/integration/network/prepare_ros_network.sh"
  exec "$ROOT_DIR/start_host.sh" "${host_args[@]}"
fi
