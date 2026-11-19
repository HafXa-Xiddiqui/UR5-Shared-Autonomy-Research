#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=========================================="
echo " MULTI-ROBOT COLLABORATION"
echo " UR5 + UR7e | Gazebo Harmonic"
echo "=========================================="

# Build combined Gazebo world
python3 "$HERE/scripts/build_dynamic_world.py"
python3 "$HERE/scripts/stabilize_robots.py"

if [[ "${1:-}" == "--build-only" ]]; then
    exit 0
fi

cleanup() {
    echo "Stopping robot description publishers..."
    kill "$UR5_PID" "$UR7E_PID" 2>/dev/null || true
    wait "$UR5_PID" "$UR7E_PID" 2>/dev/null || true
}

# Start UR5 robot_state_publisher
echo "Starting UR5 robot description..."

ros2 run robot_state_publisher robot_state_publisher \
    "$HERE/generated/ur5_controlled.urdf" \
    --ros-args \
    -r __ns:=/ur5 -r /tf:=/ur5/tf_local -r /tf_static:=/ur5/tf_static_local \
    -p use_sim_time:=true &

UR5_PID=$!

# Start UR7e robot_state_publisher
echo "Starting UR7e robot description..."

ros2 run robot_state_publisher robot_state_publisher \
    "$HERE/generated/ur7e_controlled.urdf" \
    --ros-args \
    -r __ns:=/ur7e -r /tf:=/ur7e/tf_local -r /tf_static:=/ur7e/tf_static_local \
    -p use_sim_time:=true &

UR7E_PID=$!

trap cleanup EXIT INT TERM

# Give both publishers a chance to initialize
sleep 2

if ! kill -0 "$UR5_PID" 2>/dev/null; then
    echo "ERROR: UR5 robot_state_publisher exited."
    exit 1
fi

if ! kill -0 "$UR7E_PID" 2>/dev/null; then
    echo "ERROR: UR7e robot_state_publisher exited."
    exit 1
fi

echo ""
echo "Starting complete Gazebo environment..."
echo ""

gz sim -r \
    "$HERE/generated/pick_place_two_robots_dynamic.sdf"
