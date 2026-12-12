#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-}"
PROFILE="${2:-${ROOT_DIR}/config/portable_robot.example.conf}"

usage() {
  cat <<'EOF'
Usage: scripts/port_robot.sh {check|build|launch|test|test-hardware} [profile.conf]
  check   Validate profile, paths and launch graph; no robot motion.
  build   Build only navigation/formation packages, then run check.
  launch  Start configured bringup, localization, navigation and formation.
  test    Check live ROS topics, TF and nodes without sending motion commands.
  test-hardware  Check only existing vehicle topics and TF without starting algorithms.
EOF
}

if [[ "$MODE" == --help || "$MODE" == -h || -z "$MODE" ]]; then
  usage
  exit 0
fi
if [[ "$MODE" != check && "$MODE" != build && "$MODE" != launch && "$MODE" != test && "$MODE" != test-hardware ]]; then
  usage >&2
  exit 2
fi
if [[ ! -f "$PROFILE" ]]; then
  echo "Profile not found: $PROFILE" >&2
  exit 2
fi

cd "$ROOT_DIR"
source "$ROOT_DIR/src/ros_motion_planning/scripts/env.sh"
# The profile is trusted local shell configuration, like config/robot_start.conf.
# shellcheck disable=SC1090
source "$PROFILE"

fail() { echo "[port_robot] $*" >&2; exit 2; }
resolve_file() {
  local path="$1"
  [[ -z "$path" ]] && return 0
  [[ "$path" == /* ]] && printf '%s' "$path" || printf '%s/%s' "$ROOT_DIR" "$path"
}
required() {
  local key="$1"
  [[ -n "${!key:-}" ]] || fail "Set $key in $PROFILE"
}

required ROS_MASTER_URI_VALUE
required ROS_IP_VALUE
required ROBOT_ID
required ROBOT_IDS
required ROBOT_NAMESPACE
required COSTMAP_COMMON_CONFIG
required SHAPE_ASSEMBLY_CONFIG
required MY_LOCAL_PLANNER_CONFIG
required GLOBAL_COSTMAP_CONFIG
required LOCAL_COSTMAP_CONFIG
required SCAN_TOPIC
required ODOM_TOPIC
required VELOCITY_TOPIC
required LASER_FRAME
required BASE_FRAME
required ODOM_FRAME
required MAP_FRAME
required CMD_VEL_TOPIC

[[ "$ROBOT_ID" =~ ^[1-9][0-9]*$ ]] || fail 'ROBOT_ID must be a positive integer'
ROBOT_NAMESPACE_PREFIX="${ROBOT_NAMESPACE_PREFIX:-robot}"
[[ "$ROBOT_NAMESPACE" == "${ROBOT_NAMESPACE_PREFIX}${ROBOT_ID}" ]] || fail 'ROBOT_NAMESPACE must match ROBOT_NAMESPACE_PREFIX + ROBOT_ID'
[[ "$MAP_FRAME" == map ]] || fail 'Current navigation stack requires MAP_FRAME=map'
[[ "$CMD_VEL_TOPIC" == "/${ROBOT_NAMESPACE}/cmd_vel" ]] || fail 'Adapter must expose /<robot>/cmd_vel'
TWIST_CMD_TOPIC="${TWIST_CMD_TOPIC:-$CMD_VEL_TOPIC}"
[[ "$TWIST_CMD_TOPIC" == "/${ROBOT_NAMESPACE}/"* ]] || fail 'TWIST_CMD_TOPIC must be inside the robot namespace'
[[ "$SCAN_TOPIC" == /* && "$ODOM_TOPIC" == "/${ROBOT_NAMESPACE}/"* && "$VELOCITY_TOPIC" == "/${ROBOT_NAMESPACE}/"* ]] || fail 'SCAN_TOPIC must be absolute; ODOM_TOPIC and VELOCITY_TOPIC must be inside the robot namespace'
[[ "$ROS_IP_VALUE" != 127.* ]] || fail 'ROS_IP_VALUE must be reachable from the host'

clean_ids="${ROBOT_IDS//[[:space:]\[\]]/}"
[[ "$clean_ids" =~ ^[1-9][0-9]*(,[1-9][0-9]*)*$ ]] || fail 'ROBOT_IDS must look like [3,4,7]'
IFS=',' read -r -a ids <<< "$clean_ids"
found=0
for id in "${ids[@]}"; do
  [[ "$id" == "$ROBOT_ID" ]] && found=1
done
[[ "$found" == 1 ]] || fail 'ROBOT_ID is absent from ROBOT_IDS'
[[ "$(printf '%s\n' "${ids[@]}" | sort -u | wc -l)" -eq "${#ids[@]}" ]] || fail 'ROBOT_IDS contains duplicates'
AGENT_NUMBER="${#ids[@]}"

GRAPH_PLANNER_CONFIG="${GRAPH_PLANNER_CONFIG:-$ROOT_DIR/src/ros_motion_planning/src/sim_env/config/planner/graph_planner_params.yaml}"

for key in GRAPH_PLANNER_CONFIG BRINGUP_LAUNCH LOCALIZATION_LAUNCH COSTMAP_COMMON_CONFIG SHAPE_ASSEMBLY_CONFIG MY_LOCAL_PLANNER_CONFIG GLOBAL_COSTMAP_CONFIG LOCAL_COSTMAP_CONFIG; do
  value="$(resolve_file "${!key:-}")"
  printf -v "$key" '%s' "$value"
  [[ -z "$value" || -f "$value" ]] || fail "$key file not found: $value"
done

unset ROS_HOSTNAME
export ROS_MASTER_URI="$ROS_MASTER_URI_VALUE"
export ROS_IP="$ROS_IP_VALUE"

launch_args=(
  "robot_namespace:=$ROBOT_NAMESPACE"
  "namespace_prefix:=$ROBOT_NAMESPACE_PREFIX"
  "agent_id:=$ROBOT_ID"
  "agent_number:=$AGENT_NUMBER"
  "robot_ids:=$ROBOT_IDS"
  "bringup_launch:=${BRINGUP_LAUNCH:-}"
  "localization_launch:=${LOCALIZATION_LAUNCH:-}"
  "costmap_common_config:=$COSTMAP_COMMON_CONFIG"
  "shape_assembly_config:=$SHAPE_ASSEMBLY_CONFIG"
  "my_local_planner_config:=$MY_LOCAL_PLANNER_CONFIG"
  "graph_planner_config:=$GRAPH_PLANNER_CONFIG"
  "global_costmap_config:=$GLOBAL_COSTMAP_CONFIG"
  "local_costmap_config:=$LOCAL_COSTMAP_CONFIG"
  "scan_topic:=$SCAN_TOPIC"
  "laser_frame:=$LASER_FRAME"
  "base_frame:=$BASE_FRAME"
  "odom_frame:=$ODOM_FRAME"
  "robot_odom_topic_suffix:=${ODOM_TOPIC#/${ROBOT_NAMESPACE}}"
  "twist_cmd_topic:=$TWIST_CMD_TOPIC"
  "shape_source:=${SHAPE_SOURCE:-mat}"
  "shape_type:=${SHAPE_TYPE:-rectangle}"
  "shape_scale:=${SHAPE_SCALE:-1.0}"
)
launch_file="$ROOT_DIR/src/formation_robot/launch/portable_robot.launch"

case "$MODE" in
  build)
    catkin_make -DCATKIN_WHITELIST_PACKAGES='formation_msgs;formation_robot;sim_env;utils;curve_generation;global_planner;voronoi_layer;graph_planner;my_planner'
    roslaunch --nodes "$launch_file" "${launch_args[@]}"
    ;;
  check)
    roslaunch --nodes "$launch_file" "${launch_args[@]}"
    echo '[port_robot] Profile and launch graph OK'
    ;;
  launch)
    "$ROOT_DIR/integration/network/prepare_ros_network.sh"
    if [[ "$ROBOT_NAMESPACE_PREFIX" == robot_ && "$ROBOT_ID" =~ ^[1-6]$ ]]; then
      python3 "$ROOT_DIR/scripts/worm_tf_relay.py" --ensure
    fi
    exec roslaunch "$launch_file" "${launch_args[@]}"
    ;;
  test|test-hardware)
    test_args=()
    if [[ "$MODE" == test-hardware ]]; then
      test_args+=(--hardware-only)
    fi
    exec python3 "$ROOT_DIR/scripts/test_portable_robot.py" \
      --namespace "$ROBOT_NAMESPACE" --scan "$SCAN_TOPIC" --odom "$ODOM_TOPIC" \
      --velocity "$VELOCITY_TOPIC" --robot-ids "$clean_ids" \
      --map-frame "$MAP_FRAME" --odom-frame "$ODOM_FRAME" \
      --base-frame "$BASE_FRAME" --laser-frame "$LASER_FRAME" \
      --cmd-vel "$CMD_VEL_TOPIC" --twist-cmd "$TWIST_CMD_TOPIC" \
      "${test_args[@]}"
    ;;
esac
