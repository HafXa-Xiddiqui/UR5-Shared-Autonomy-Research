#!/usr/bin/env bash
# OPTIONAL alternative to 02_moveit_rviz.sh: identical MoveIt + RViz launch,
# plus a finer OMPL edge collision-check resolution for ur_manipulator.
# Planning-side only; the UR driver and controllers are not touched.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
echo 'After MoveIt is up, verify in another terminal (expect 0.0005):'
echo '  ros2 param get /move_group ompl.ur_manipulator.longest_valid_segment_fraction'
exec ros2 launch "$ROOT/launch/ur_moveit_fine_collision.launch.py"
