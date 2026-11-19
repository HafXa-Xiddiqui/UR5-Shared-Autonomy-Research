# UR5 Reactive Motion Planning — Simulation v1.8.1

**RRT-Connect + MoveIt Servo + virtual obstacle → proactive stop → replan → continue.**

This is the **original working simulation-only algorithm** from `ur5_rrt_servo_relaxed_v1_8_1_SEARCH_FIX.zip` (9 Nov 2026), repackaged as a clean **ROS 2 Jazzy / VS Code workspace**. The planner, controller integration, obstacle logic and Python tests are preserved; only project-level documentation and helper scripts were added.

> **MOCK HARDWARE ONLY.** Do not use this workspace with the physical UR5. Disconnect the real robot from the control network before running. The demo refuses to run if it detects non-mock hardware or an incompatible controller. ROS domain `47` is used in all commands below to reduce accidental cross-talk with other ROS sessions; domain isolation does **not** substitute for physical disconnection.

## What the simulation demonstrates

1. Select a valid mock starting configuration (`auto` tries `bent-sim`, then `real-snapshot`).
2. Generate a multi-joint RRT-Connect path to a reachable goal.
3. Locate a **virtual** collision box that blocks the future path but admits a valid alternative.
4. Follow the initial path with MoveIt Servo **JointJog** via `forward_position_controller`.
5. Introduce the virtual obstacle; stop, confirm that the future path is blocked, and compute a clearance-ranked replanned path.
6. Continue with Servo to the original target, reporting the final joint error.

This is a ROS 2 `ros2_control` **mock-hardware** simulation. It is **not** Gazebo / URSim, not a perception demonstration, and not a safety-rated collision avoidance system. The obstacle is software-generated, not seen by a camera.

## Requirements

- Ubuntu 24.04 with **ROS 2 Jazzy** installed at `/opt/ros/jazzy`.
- Installed `ur_robot_driver`, `ur_moveit_config`, `moveit_servo`, `ros2_control`, `colcon`, and package dependencies declared in `src/ur5_rrt_servo_relaxed/package.xml`.
- Existing calibration YAML at `~/ur5_calibration.yaml` (used for the mock robot model; the launch helper checks that this file exists).
- Use **only one** mock `/controller_manager`, one `/move_group`, and one `/servo_node` on ROS domain `47`.
- The physical UR5 must be disconnected. Do **not** start the real robot driver in these terminals.

First verify installed packages in a new terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix ur_robot_driver
ros2 pkg prefix ur_moveit_config
ros2 pkg prefix moveit_servo
ls -l ~/ur5_calibration.yaml
```

## Open in VS Code

Download and extract the ZIP in your Linux home folder so the directory becomes `~/ur5_reactive_simulation`:

```bash
cd ~
unzip -o ~/Downloads/UR5_Reactive_Simulation_FINAL_v1_8_1.zip -d ~/
code ~/ur5_reactive_simulation
```

In VS Code, select **Terminal → New Terminal** for each of the three terminal sessions. All commands below use the **new, isolated simulation workspace**, **not** your real-hardware `~/ur5_reactive_ws`.

## Start from a clean simulation session — three terminals

Make sure any old mock/real UR5 ROS launches in domain `47` have been stopped; otherwise duplicate nodes can invalidate the test. **Disconnect the real robot before continuing.**

### Terminal 1 — Mock UR5 driver (leave running)

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5 \
  robot_ip:=192.0.2.1 \
  use_mock_hardware:=true \
  kinematics_params_file:="$HOME/ur5_calibration.yaml" \
  initial_joint_controller:=forward_position_controller \
  launch_rviz:=false
```

**Expected:** a `mock_components/GenericSystem` hardware component and an **active** `forward_position_controller`. The address `192.0.2.1` is only a non-routable placeholder; mock mode must remain `true`.

### Terminal 2 — MoveIt + Servo + RViz (leave running)

Wait until Terminal 1 finishes loading its controllers.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47
ros2 launch ur_moveit_config ur_moveit.launch.py \
  ur_type:=ur5 \
  launch_rviz:=true \
  launch_servo:=true
```

**Critical:** `launch_servo:=true` must be present. Otherwise the demo stops with `Service not available: /servo_node/switch_command_type` (the exact error we saw earlier).

### Terminal 3 — Build, verify, then run the demo

```bash
cd ~/ur5_reactive_simulation
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47
colcon build --symlink-install --packages-select ur5_rrt_servo_relaxed
source install/local_setup.bash
ros2 pkg executables ur5_rrt_servo_relaxed
```

Expected executable: `ur5_rrt_servo_relaxed rrt_servo_demo`.

**Check the running environment** before invoking the demo:

```bash
ros2 control list_hardware_components | grep 'plugin name'
ros2 control list_controllers | grep -E 'forward_position_controller|scaled_joint_trajectory_controller'
ros2 service list | grep -E '/plan_kinematic_path|/servo_node/switch_command_type'
```

Required: `mock_components/GenericSystem`, `forward_position_controller` **active**, **no active scaled trajectory controller**, and services `/plan_kinematic_path` and `/servo_node/switch_command_type` available.

**A. Dry run (recommended first; does not move mock joints):**

```bash
UR5_MOCK_ONLY_CONFIRM=YES ros2 run ur5_rrt_servo_relaxed rrt_servo_demo \
  --min-z 0.00 --start auto
```

Expected success includes `DRY RUN PASS` and `NO robot motion requested.` The dry run must still contact MoveIt and Servo services; it can take time to search valid routes.

**B. Execute the whole working simulation (mock joints move, no physical robot):**

```bash
UR5_MOCK_ONLY_CONFIRM=YES ros2 run ur5_rrt_servo_relaxed rrt_servo_demo \
  --min-z 0.00 --start auto --execute-mock
```

Expected end-of-run success in this version:

```
FINAL RESULT: PASS_RELAXED_UPPER_TCP_RRT_SERVO_REPLAN_CONTINUE (MOCK ONLY)
```

You should also see log stages such as `FOLLOW START`, `PROACTIVE STOP + BLOCKED ORIGINAL PATH CONFIRMED`, `CLEARANCE REPLAN SELECTED`, `REPLAN PASS`, and `PASS: target reached`. **A valid route is not guaranteed in every scene**; failed guards stop rather than claim success.

**C. Optional comparison: turn optimization off** (planning-only):

```bash
UR5_MOCK_ONLY_CONFIRM=YES ros2 run ur5_rrt_servo_relaxed rrt_servo_demo \
  --min-z 0.00 --start auto --no-optimize
```

**D. Other start variants** (use only if you want to reproduce one explicitly):

```bash
# Use only the 'bent-sim' simulated starting joints
UR5_MOCK_ONLY_CONFIRM=YES ros2 run ur5_rrt_servo_relaxed rrt_servo_demo \
  --min-z 0.00 --start bent-sim --execute-mock

# Use only the stored 'real-snapshot' numbers, still on MOCK hardware
UR5_MOCK_ONLY_CONFIRM=YES ros2 run ur5_rrt_servo_relaxed rrt_servo_demo \
  --min-z 0.00 --start real-snapshot --execute-mock
```

The `real-snapshot` option is **just a six-joint numeric pose preset inside the mock demo**. It does *not* connect to real hardware.

### Shortcuts: included scripts

Instead of typing the long commands, open **three separate terminals** in VS Code and run:

| Terminal | Command | Purpose |
|---|---|---|
| 1 | `bash scripts/01_mock_driver.sh` | Mock driver / forward position controller |
| 2 | `bash scripts/02_moveit_servo_rviz.sh` | MoveIt + Servo + RViz |
| 3 | `bash scripts/03_build.sh` | Build once |
| 3 | `bash scripts/04_environment_check.sh` | Confirm mock hardware and services |
| 3 | `bash scripts/05_dry_run.sh` | Plan only |
| 3 | `bash scripts/06_execute_mock.sh` | Full mock stop/replan/continue demo |

Each script sets `ROS_DOMAIN_ID=47` and sources ROS; `03_build.sh` builds the local workspace. Start terminals in numerical order, leaving 1 and 2 open. Scripts 5 and 6 source the workspace automatically.

## Project layout

```
ur5_reactive_simulation/
├── README.md                      # This three-terminal runbook
├── src/
│   └── ur5_rrt_servo_relaxed/     # Original v1.8.1 package, preserved
│       ├── README.md             # Original technical release notes
│       ├── package.xml
│       ├── setup.py / setup.cfg
│       ├── ur5_rrt_servo_relaxed/
│       │   ├── main.py           # RRT, virtual obstacle, Servo, replanning
│       │   ├── clearance.py      # Clearance qualification/ranking
│       │   ├── optimization.py
│       │   ├── optimization_policy.py
│       │   ├── path.py
│       │   ├── search_policy.py
│       │   └── workspace.py
│       └── tests/                 # Offline Python unit tests
├── scripts/                       # Convenience commands for each terminal
├── docs/TROUBLESHOOTING.md
└── .vscode/settings.json
```

## Tests and shutdown

Run the original offline tests without launching ROS (on a machine with `pytest`):

```bash
cd ~/ur5_reactive_simulation/src/ur5_rrt_servo_relaxed
python3 -m pytest -q tests
```

Stop the demo with `Ctrl+C` in Terminal 3; then `Ctrl+C` in Terminals 2 and 1. The demo attempts to publish zero JointJog commands when interrupted; this is **not** a certified protective stop. Do not use it as one.

## Important limitations

- Virtual obstacle detection is programmatically injected into MoveIt; there is **no physical sensor**.
- Clearance proxy distances are based on selected joint-link frame origins, **not** physical body-surface clearance.
- Collision checking samples discrete points; continuous swept collisions are not guaranteed to be detected.
- MoveIt Servo collision status is **not** a safety-rated stop signal.
- This archived successful simulation is **not** the new experimental real-hardware bridge. Do not copy `--execute-mock` logic into a real-robot driver.
- Details of v1.8 versus v1.8.1 optimization and selected-start behavior are in `src/ur5_rrt_servo_relaxed/README.md`.

## Upstream references

- UR ROS 2 driver startup: https://docs.universal-robots.com/Universal_Robots_ROS_Documentation/jazzy/doc/ur_robot_driver/ur_robot_driver/doc/usage/startup.html
- Official MoveIt launch (including `launch_servo` argument): https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_moveit_config/launch/ur_moveit.launch.py
- Official UR Servo configuration: https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_moveit_config/config/ur_servo.yaml
