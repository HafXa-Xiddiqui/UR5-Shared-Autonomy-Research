#!/usr/bin/env bash
# This WILL command REAL robot motion, but only after staged in-program confirmations.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
START="${1:-bent-sim}"
case "$START" in bent-sim|real-snapshot|auto) ;; *) echo 'Use bent-sim, real-snapshot, or auto' >&2; exit 2;; esac
printf '\nDANGER: REAL UR5 PHYSICAL MOTION. Original mock start bent-sim can be >2 rad away.\n'
printf 'Inspect each exact trajectory in RViz AND its physical swept workspace.\n'
printf 'At a low pendant speed large moves may take many minutes.\n'
read -r -p 'Type READY FOR SUPERVISED REAL MOTION to start multi-stage program: ' response
[[ "$response" == 'READY FOR SUPERVISED REAL MOTION' ]] || exit 2
export UR5_EXACT_SIM_REAL_ACK=YES
exec ros2 run ur5_sim_exact_real_run run_original_sim_real --execute --start "$START"
