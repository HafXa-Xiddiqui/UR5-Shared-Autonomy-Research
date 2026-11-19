#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$ROOT"
colcon build --symlink-install --packages-select ur5_real_return_start ur5_sim_exact_real_run
source install/local_setup.bash
ros2 pkg executables ur5_sim_exact_real_run
