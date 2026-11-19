#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/_sim_env.sh"
CALIBRATION_FILE="$HOME/ur5_calibration.yaml"
if [[ ! -f "$CALIBRATION_FILE" ]]; then
  echo "Missing calibration YAML: $CALIBRATION_FILE" >&2
  echo 'Set up this mock-model YAML before launching; see README.md' >&2
  exit 1
fi
echo 'MOCK ONLY: ensure the physical UR5 is disconnected from the control network.'
exec ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5 \
  robot_ip:=192.0.2.1 \
  use_mock_hardware:=true \
  "kinematics_params_file:=$CALIBRATION_FILE" \
  initial_joint_controller:=forward_position_controller \
  launch_rviz:=false
