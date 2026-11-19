# Real UR5 Return to Frozen Saved Start v0.1.1

This package fixes one specific workflow gap in the older `ur5_real_start_pose`: the original start target is immutable, but the robot moved since the offset candidate was prepared. The old tool refuses to execute, correctly. **Do not weaken that old check.**

This new tool measures the current joints, reads **the original target** (`~/ur5_reactive_ws/real_start_candidate.json`) in READ-ONLY mode, and, by default, merely plans/validates/previews a small, supervised return using the real `scaled_joint_trajectory_controller`. It never uses simulation start positions and does not run RRT+Servo obstacle avoidance.

Requirements: experienced operator supervising, empty verified physical swept volume; accurate UR5 calibration, attached tool and workcell obstacles entered into MoveIt; NORMAL safety, External Control program running, no Servo or other motion controller active, speed slider 5–10%, pendant + emergency stop accessible. This ROS program is **not safety rated**; MoveIt collision checks are sampled and modeled objects only.

## v0.1.1 — timing correction after plan-only rejected an under-2-second trajectory

The underlying small path can pass collision and joint-envelope checks while MoveIt assigns a duration below the utility's conservative minimum. This release **uniformly slows the planned trajectory** to at least 6 seconds, scales its waypoint velocities by the same factor and accelerations by the factor squared, and checks conservative per-joint velocity, acceleration, and segment-rate limits. It does not change any planned joint positions, the original target JSON, the physical controller, or collision and start-state checks. If any check fails it stops without saving or commanding a trajectory. Execution still requires a fresh saved plan and **explicit local confirmation**.

This is a motion-software sanity check, not a safety-rated speed limiter. The pendant speed scaling is an additional limit, not a substitute for risk assessment. With the low pendant slider the actual elapsed time can be much longer than 6 seconds.

## Install (separate package; old saved target and utility unchanged)

```bash
cd ~/ur5_reactive_ws
unzip -o ~/Downloads/ur5_real_return_start_v0_1_1_TIMING_FIX.zip -d src/
source /opt/ros/jazzy/setup.bash
colcon build --paths src/ur5_real_return_start \
  --packages-select ur5_real_return_start \
  --build-base build_return_v01 --install-base install_return_v01 --symlink-install
(cd src/ur5_real_return_start && python3 setup.py egg_info)
PKG="$HOME/ur5_reactive_ws/install_return_v01/ur5_real_return_start"
export AMENT_PREFIX_PATH="$PKG:$AMENT_PREFIX_PATH"
export PYTHONPATH="$HOME/ur5_reactive_ws/src/ur5_real_return_start:$PYTHONPATH"
ros2 pkg prefix ur5_real_return_start
```

## Step 1: PLAN ONLY (default; does not move robot)

```bash
UR5_REAL_START_ACK=YES ros2 run ur5_real_return_start return_to_start
```

Output `RETURN PLAN-ONLY PASS`, path published on `/display_planned_path`, saved plan to `~/ur5_reactive_ws/real_return_to_start_plan.json`. Inspect in RViz **and** the physical robot workcell. If the saved plan already exists, archive it deliberately before making a new plan. Original frozen start record is never modified.

## Step 2: later only after operator visual review — execute saved path

```bash
UR5_REAL_START_ACK=YES ros2 run ur5_real_return_start return_to_start --execute
```

The utility loads the exact reviewed trajectory, checks target SHA256, start drift <=0.010rad, hardware and active controller, stationary joints, NORMAL status, fresh feedback, max single-joint move 0.12rad, total joint path length <=0.40rad, max departure <=0.18rad, verifies all sampled MoveIt states, verifies the plan start and end, and requires local typed confirmation `MOVE REAL UR5` before any physical motion request. At the final moment, it rechecks hardware, status, joint drift, and sampled state validity.

The tool does **not** guarantee safe physical clearance and cannot replace supervising an actual robot in a real, accurately modeled cell.

## Step 3: verify-only

```bash
UR5_REAL_START_ACK=YES ros2 run ur5_real_return_start return_to_start --verify-only
```

Checks the live joints against the **original** target, max per-joint error <=0.020rad and speeds <=0.025rad/s continuously for 1.1s. Does not move the robot.

If the controller accepts the action but an exception occurs, DO NOT blindly re-execute. Run verify-only first.

Do NOT run the existing `ur5_rrt_servo_relaxed --execute-mock` program on real hardware. It is hardcoded for mock only. Servo handoff remains separate work.
