#!/usr/bin/env bash
set -eo pipefail
worm_dry_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
worm_dry_args=("$@")
set --
source "$worm_dry_root/src/ros_motion_planning/scripts/env.sh"
exec python3 "$worm_dry_root/scripts/test_worm_gather_dry_run.py" "${worm_dry_args[@]}"
