#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
exec ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5 launch_rviz:=true launch_servo:=false
