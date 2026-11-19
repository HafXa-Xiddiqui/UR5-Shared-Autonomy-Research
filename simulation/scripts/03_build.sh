#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/_sim_env.sh"
cd "$ROOT_DIR"
colcon build --symlink-install --packages-select ur5_rrt_servo_relaxed
source install/local_setup.bash
ros2 pkg executables ur5_rrt_servo_relaxed
