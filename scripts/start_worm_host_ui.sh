#!/usr/bin/env bash
# Start the host UI with the dedicated worm fleet configuration.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT_DIR/config/host_start.worm.conf"
export ROS_MASTER_URI="$ROS_MASTER_URI_VALUE"
export ROS_IP="$ROS_IP_VALUE"

exec "$ROOT_DIR/start_host_ui.sh" --config "$ROOT_DIR/config/host_start.worm.conf"
