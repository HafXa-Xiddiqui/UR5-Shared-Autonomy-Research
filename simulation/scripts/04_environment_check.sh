#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/_sim_env.sh"
echo '=== Simulation domain ==='
echo "$ROS_DOMAIN_ID"
echo '=== Hardware (must be mock_components/GenericSystem) ==='
ros2 control list_hardware_components | grep -E 'Hardware Component|plugin name|state:' || true
echo '=== Motion controllers (forward position must be active) ==='
ros2 control list_controllers | grep -E 'forward_position_controller|scaled_joint_trajectory_controller|joint_trajectory_controller' || true
echo '=== Planner + Servo services ==='
ros2 service list | grep -E '/plan_kinematic_path|/servo_node/switch_command_type' || true
