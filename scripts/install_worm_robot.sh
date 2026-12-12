#!/usr/bin/env bash
# Add the worm navigation adapter to an existing Melodic workspace.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-}"
TARGET="${2:-}"
REMOTE_WS="${3:-/home/wheeltec/worm_final}"

usage() {
  cat <<'EOF'
Usage: scripts/install_worm_robot.sh {check|install} user@host [absolute_remote_ws]
  check    Compare the adapter and network setup files with the existing remote workspace.
  install  Add only missing adapter files; fail if an existing file differs.

The script uses normal SSH authentication. The robot's existing LiDAR, TF,
mapping, keyboard, and vendor navigation files are never modified.
EOF
}

if [[ "$MODE" == --help || "$MODE" == -h || -z "$MODE" ]]; then
  usage
  exit 0
fi
[[ "$MODE" == check || "$MODE" == install ]] || { usage >&2; exit 2; }
[[ "$TARGET" =~ ^[A-Za-z0-9_.-]+@[A-Za-z0-9_.:-]+$ ]] || { echo 'Expected user@host' >&2; exit 2; }
[[ "$REMOTE_WS" =~ ^/[A-Za-z0-9_./-]+$ ]] || { echo 'Expected an absolute remote workspace path without spaces' >&2; exit 2; }

sources=(
  "integration/worm_final/amcl_periodic_scan.py"
  "integration/worm_final/nav_twist_to_command.py"
  "integration/worm_final/nav_twist_bridge.launch"
  "integration/worm_final/worm_gather_bringup.launch"
  "integration/worm_final/start_worm_robot.sh"
  "integration/network/worm-network-prepare"
  "integration/network/prepare_ros_network.sh"
  "scripts/install_ros_network.sh"
)
destinations=(
  "src/turn_on_wheeltec_robot/scripts/amcl_periodic_scan.py"
  "src/wheeltec_robot_rc/scripts/nav_twist_to_command.py"
  "src/wheeltec_robot_rc/launch/nav_twist_bridge.launch"
  "src/turn_on_wheeltec_robot/launch/worm_gather_bringup.launch"
  "start_worm_robot.sh"
  "integration/network/worm-network-prepare"
  "integration/network/prepare_ros_network.sh"
  "scripts/install_ros_network.sh"
)
hashes=()
for source in "${sources[@]}"; do
  [[ -f "$ROOT_DIR/$source" ]] || { echo "Missing source: $source" >&2; exit 2; }
  hashes+=("$(sha256sum "$ROOT_DIR/$source" | cut -d' ' -f1)")
done

remote_check() {
  local require_all="$1"
  ssh "$TARGET" bash -s -- "$REMOTE_WS" "$require_all" "${hashes[@]}" <<'REMOTE'
set -euo pipefail
root="$1"
require_all="$2"
shift 2
paths=(
  "src/turn_on_wheeltec_robot/scripts/amcl_periodic_scan.py"
  "src/wheeltec_robot_rc/scripts/nav_twist_to_command.py"
  "src/wheeltec_robot_rc/launch/nav_twist_bridge.launch"
  "src/turn_on_wheeltec_robot/launch/worm_gather_bringup.launch"
  "start_worm_robot.sh"
  "integration/network/worm-network-prepare"
  "integration/network/prepare_ros_network.sh"
  "scripts/install_ros_network.sh"
)
[[ -d "$root/src/wheeltec_robot_rc" && -d "$root/src/turn_on_wheeltec_robot" ]] || {
  echo "Not a worm_final workspace: $root" >&2
  exit 2
}
for i in "${!paths[@]}"; do
  path="$root/${paths[$i]}"
  if [[ ! -e "$path" ]]; then
    if [[ "$require_all" == true ]]; then
      echo "MISSING ${paths[$i]}" >&2
      exit 3
    fi
    echo "ADD ${paths[$i]}"
    shift
    continue
  fi
  actual="$(sha256sum "$path" | cut -d' ' -f1)"
  if [[ "$actual" != "${1}" ]]; then
    echo "DIFFERENT ${paths[$i]}: inspect manually; no overwrite" >&2
    exit 4
  fi
  echo "OK ${paths[$i]}"
  shift
done
REMOTE
}

if [[ "$MODE" == check ]]; then
  remote_check true
  exit
fi

remote_check false
staging="$(mktemp -d)"
trap 'rm -rf "$staging"' EXIT
for i in "${!sources[@]}"; do
  dest="$staging/${destinations[$i]}"
  mkdir -p "$(dirname "$dest")"
  cp "$ROOT_DIR/${sources[$i]}" "$dest"
done
rsync -a --ignore-existing "$staging/" "$TARGET:$REMOTE_WS/"
remote_check true
echo '[install_worm_robot] Adapter files match; existing robot files were preserved.'
