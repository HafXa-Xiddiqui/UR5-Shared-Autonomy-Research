#!/usr/bin/env bash
# Starts the REAL hardware driver. This does NOT launch the experiment.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
CAL_FILE="${UR5_CALIBRATION_FILE:-$HOME/ur5_calibration.yaml}"
[[ -r "$CAL_FILE" ]] || { echo "Calibration file missing: $CAL_FILE" >&2; exit 2; }
[[ -n "${UR5_ROBOT_IP:-}" ]] || { echo "Set UR5_ROBOT_IP on this private lab machine before starting the real driver." >&2; exit 2; }
read -r -p "Confirm REAL UR5 driver (robot IP ${UR5_ROBOT_IP}), no existing driver, cell safe [type REAL]: " response
[[ "$response" == REAL ]] || exit 2
exec ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5 robot_ip:="$UR5_ROBOT_IP" use_mock_hardware:=false \
  headless_mode:=true kinematics_params_file:="$CAL_FILE" \
  initial_joint_controller:=scaled_joint_trajectory_controller launch_rviz:=false
