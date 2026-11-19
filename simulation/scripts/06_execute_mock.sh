#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/_sim_env.sh"
cd "$ROOT_DIR"
if [[ ! -r install/local_setup.bash ]]; then echo 'Build first: bash scripts/03_build.sh' >&2; exit 1; fi
source install/local_setup.bash
export UR5_MOCK_ONLY_CONFIRM=YES
echo 'MOCK-ONLY execution. Physical UR5 must be disconnected.'
exec ros2 run ur5_rrt_servo_relaxed rrt_servo_demo --min-z 0.00 --start auto --execute-mock "$@"
