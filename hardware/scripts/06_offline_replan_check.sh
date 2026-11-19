#!/usr/bin/env bash
# PLANNING ONLY: never sends a trajectory. Needs MoveIt (02 or 02b) running.
# No arguments: replays the newest record from a real run, or reconstructs the
# bent-sim problem if no record exists yet. Any arguments are passed through:
#   bash scripts/06_offline_replan_check.sh --record ~/ur5_reactive_ws/replan_records/replan_X.json --trials 10
#   bash scripts/06_offline_replan_check.sh --reconstruct --start bent-sim --trials 10
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ $# -eq 0 ]]; then
  latest="$(ls -1t "$HOME"/ur5_reactive_ws/replan_records/replan_*.json 2>/dev/null | head -n 1 || true)"
  if [[ -n "$latest" ]]; then
    set -- --record "$latest"
  else
    set -- --reconstruct --start bent-sim --save-record "$HOME/ur5_reactive_ws/replan_records/reconstructed_bent_sim.json"
  fi
fi
echo "PLANNING ONLY (no motion): replan_offline $*"
exec ros2 run ur5_sim_exact_real_run replan_offline "$@"
