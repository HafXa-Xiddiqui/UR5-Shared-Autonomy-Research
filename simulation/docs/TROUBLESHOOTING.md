# Troubleshooting (mock simulation only)

## `/servo_node/switch_command_type` unavailable

MoveIt may be running without Servo. Check **Terminal 2** was launched with `launch_servo:=true`:

```bash
export ROS_DOMAIN_ID=47
ros2 node list | grep -E 'move_group|servo_node'
ros2 service list | grep switch_command_type
```

If missing, stop the incorrect MoveIt launch and start Terminal 2 with `bash scripts/02_moveit_servo_rviz.sh`. Don't start a second `/move_group` or Servo node on the same domain.

## `REFUSED: non-mock hardware discovered`

Do **not** bypass this guard. Stop the demo, verify the physical UR5 is disconnected, and check which ROS domain and hardware manager are active:

```bash
printenv ROS_DOMAIN_ID
ros2 control list_hardware_components
```

Only `mock_components/GenericSystem` is acceptable. Ensure no real hardware launch is running on domain 47.

## `Expected ONLY forward_position_controller ...`

The simulation must have `forward_position_controller` **active**, and trajectory controllers **inactive**. The Terminal 1 launch must specify:

```
use_mock_hardware:=true
initial_joint_controller:=forward_position_controller
```

Inspect `ros2 control list_controllers`. Do not activate scaled trajectory control to run this mock package.

## `moveit_servo.check_collisions` / planning scene parameter mismatched

The package checks live Servo parameters and refuses unverified collision monitoring. Inspect the actual config and node:

```bash
ros2 param list /servo_node | grep -E 'moveit_servo|planning_scene'
ros2 param get /servo_node moveit_servo.check_collisions
ros2 param get /servo_node moveit_servo.monitored_planning_scene_topic
```

Keep the original UR Servo config paired with the installed UR/MoveIt versions. Do **not** disable collision checks just to make the demo pass.

## `Package not found` after colcon build

In **Terminal 3**, run:

```bash
cd ~/ur5_reactive_simulation
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47
colcon build --symlink-install --packages-select ur5_rrt_servo_relaxed
source install/local_setup.bash
ros2 pkg executables ur5_rrt_servo_relaxed
```

If this particular machine still has Python editable-install metadata issues, the following legacy v1.8.1 fallback was used in the earlier workspace:

```bash
(cd src/ur5_rrt_servo_relaxed && python3 setup.py egg_info >/dev/null)
export PYTHONPATH="$PWD/src:$PYTHONPATH"
```

This is a workaround for Python package discovery, not a substitute for a successful `colcon` build.

## `ROS_DOMAIN_ID` mismatch / duplicate nodes

All three terminals must share `ROS_DOMAIN_ID=47`. Test:

```bash
printf '%s\n' "$ROS_DOMAIN_ID"
ros2 node list
```

Do not run two controller managers, two `/move_group` processes, or separate Servo nodes on the same domain.

## Fast DDS `RTPS_TRANSPORT_SHM` warning

This warning appeared in the physical UR5 testing too. It does not itself prove that `ros2_control` is disconnected. Check `ros2 topic hz /joint_states`, available services and actual status first. If graph discovery is unreliable, investigate Fast DDS shared-memory / participant processes; don't randomly restart the physical robot.

## `No valid route`, `No replannable obstacle`, TCP Z limit, or clearance gate

These are real algorithmic rejection reasons, not driver errors. Confirm dry-run mode first; inspect the logged `start`, `goal`, obstacle and FK clearance diagnostics. `--min-z 0.00` was used in earlier tests; changing it alters the accepted workspace. The dry run can be slow due to candidate searches.

## RViz robot seems wrong / two robot shapes visible

In RViz, distinguish the current robot model from the interactive planning-goal ghost and trajectory display. Check TF and joint states. Never use visualization alone as proof of physical safety.
