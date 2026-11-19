#!/usr/bin/env bash
set -eo pipefail
# ROS setup must be sourced with nounset disabled.
set +u
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-47}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
python3 "$HERE/scripts/build_scene.py"
if [[ "${1:-}" == "--build-only" ]]; then exit 0; fi
printf '\nLaunching UR5 + UR7e with home poses and simple grippers...\n'
exec gz sim -r "$HERE/generated/pick_place_two_robots_home.sdf"
