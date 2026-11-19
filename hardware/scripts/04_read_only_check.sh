#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
echo '=== Hardware (expect URPositionHardwareInterface, NOT mock_components) ==='
ros2 control list_hardware_components | grep -E 'plugin name|label=active' || true
echo '=== Controllers (expect scaled_joint_trajectory_controller ACTIVE) ==='
ros2 control list_controllers | grep -E 'forward_position_controller|scaled_joint_trajectory_controller' || true
echo '=== Program status (expect true) ==='
ros2 service call /dashboard_client/program_running ur_dashboard_msgs/srv/IsProgramRunning '{}'
echo '=== MoveIt planning service ==='
ros2 service list | grep /plan_kinematic_path || true
