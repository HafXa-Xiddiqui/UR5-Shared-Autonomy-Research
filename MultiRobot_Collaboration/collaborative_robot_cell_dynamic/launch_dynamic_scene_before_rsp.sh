#!/usr/bin/env bash
set -eo pipefail
set +u
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-47}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -f "$HERE/generated/ur5_controlled.urdf" || ! -f "$HERE/generated/ur7e_controlled.urdf" ]]; then
  echo 'Controlled URDF files missing: run scripts/add_gazebo_control.py first.' >&2
  exit 1
fi
python3 "$HERE/scripts/build_dynamic_world.py"
if [[ "${1:-}" == "--build-only" ]]; then exit 0; fi
printf '\nStarting ONE combined Gazebo scene (UR5 + UR7e + table + boxes).\n'
printf 'Controller loading is not yet confirmed; do not command motion.\n'
exec gz sim -r "$HERE/generated/pick_place_two_robots_dynamic.sdf"
