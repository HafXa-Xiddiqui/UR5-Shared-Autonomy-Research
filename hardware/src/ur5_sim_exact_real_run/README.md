# Original UR5 mock scenario → physical UR5 (experimental)

**This package issues physical motion commands.** It is a research prototype, **not** a safety-rated robot controller, collision sensor, protective stop, or production deployment. The code was not tested on your live UR5 or ROS installation. The original simulation's virtual obstacle is not a physical object or camera detection. Do not introduce any physical obstacle while the robot moves.

## Purpose

One launch command executes a **supervised** version of the complete *virtual-obstacle* demo, using the original v1.8.1 scenario constants:

1. Read real `/joint_states` and query the active real-UR5 driver and scaled trajectory controller.
2. Select the original mock `--start` configuration (`auto` tries `bent-sim`, then `real-snapshot`, as in the old mock) and plan a real path **from the measured UR5 pose** to that configuration. Never teleport/reset the real robot.
3. Display route in RViz. Require operator confirmation before physical motion to the simulation start. Reject unsafe/invalid modeled routes.
4. Verify physical UR5 reached the original simulation start within 0.020 radians per joint and is stationary.
5. Use the original **full-size** goal offset candidates (beginning with 0.80,-0.15,0.40,0.05,0.30,0.00) and virtual-box geometry search (wrist/forearm, 5.5-9.5cm) from v1.8.1. Start planning from **measured**, not synthetic, joints.
6. Require operator confirmation before sending the first goal trajectory through `scaled_joint_trajectory_controller/follow_joint_trajectory`.
7. Request a software action cancel at around 22% measured path progress. Demand controller cancellation acknowledgement, action status CANCELED and stationary joint feedback; otherwise abort and require operator intervention.
8. Insert the virtual obstacle into MoveIt's planning scene *after* confirmed stop. Replan with RRT-Connect from the actual measured stopped configuration.
9. Display the new path and require **another operator confirmation** before executing it. Verify final position and stationary feedback.

## Significant differences from mock

- **Not the same Servo controller.** The mock's Servo output was meant for `forward_position_controller`; this real hardware version uses the `scaled_joint_trajectory_controller` and controller-action cancellation. That stop path is experimental, not safety-rated.
- RRT-Connect is stochastic, so the new path can differ even with original start and goal.
- The mock used predetermined virtual geometry. This package does not implement sensor-based obstacle detection.
- A controller cancel alone cannot guarantee collision avoidance or a protective stop.

## Prerequisites

Real UR5 ROS 2 Jazzy driver running (correct robot-specific `kinematics_params_file`, hardware `ur_robot_driver/URPositionHardwareInterface`), `scaled_joint_trajectory_controller` active, UR program running, normal safety mode, fresh joint states. MoveIt `/move_group`, `/plan_kinematic_path`, `/check_state_validity`, `/compute_fk`, `/apply_planning_scene` and `/get_planning_scene` must be available. The original tested package `ur5_real_return_start` must be installed, and its ROS environment sourced.

The robot has to be supervised by a qualified operator with physical access to the teach pendant and emergency stop. **Only a complete real-workcell safety review and RViz path review can authorize motion.** Test first with an empty workspace. If anything unexpected occurs, stop physical robot with its proper safety system; software cancellation is not a substitute.

## Build

```bash
cd ~/ur5_reactive_ws
unzip -o ~/Downloads/UR5_Original_Simulation_REAL_RUN.zip -d src/
source /opt/ros/jazzy/setup.bash
source install_return_v01/local_setup.bash
colcon build --paths src/ur5_sim_exact_real_run \
  --packages-select ur5_sim_exact_real_run \
  --build-base build_sim_exact_real_run \
  --install-base install_sim_exact_real_run \
  --symlink-install
source install_sim_exact_real_run/local_setup.bash
ros2 pkg executables ur5_sim_exact_real_run
```

## Execute (real motion, with operator confirmations)

```bash
UR5_EXACT_SIM_REAL_ACK=YES ros2 run ur5_sim_exact_real_run run_original_sim_real --execute --start auto
```

**Warning:** `--start auto` uses original selection order, not a recorded selection from the previous successful simulation run. For reproducibility, use `--start bent-sim` or `--start real-snapshot` according to your old mock log's `UPPER START SELECTED` entry. The program logs the selected pose. Do not confirm motion if that is not the expected original successful start.

No `--overwrite`, no saved first preview is needed; all planning and re-checking happens in the single invocation. Planning happens internally because physical trajectory execution requires a collision-checked path; this is NOT a planning-only package.

## Stop conditions

The program exits without initiating a new stage if any safety/status/scene/trajectory/timing/start-tolerance/cancel/robot-stationary check fails. When an action is active and an exception occurs, the code attempts controller cancellation and explicitly warns that a physical stop has *not* been confirmed. Operators must use the robot's physical safety system when needed. The virtual obstacle is removed after this program exits if it was inserted by this process.

Do not run any old `--execute` command from the older packages while this test is active. Never launch two UR drivers/controllers for the same robot.

## v0.1.1 fix: stage-specific return envelope

Corrected a pre-execution revalidation mismatch. The route to the original
simulation start was preview-checked with the 12.0 joint-rad path envelope, but
the original executor rechecked it using the 6.5 joint-rad experimental-goal
envelope. The executor now passes the return-stage flag only for the
initialization trajectory. Start drift, live hardware/program status,
sampled modeled-collision checks, timing checks, all operator confirmations,
and the tighter goal/replan limits remain enabled.

**This is a software correction only, not physical validation of the large
return.** Re-run and physically review the entire newly planned path and
calibration/tool/workcell before any authorization. No collision model
can guarantee clearance from unmodeled obstacles. This package has not
been validated on real hardware after the patch.

## v0.2: post-stop replanning optimization (stop → replan → continue)

Only the post-stop replanning stage changed. Return-to-start, the original
goal/blocker selection, the 22 % virtual event, cancel/stop verification,
virtual-box insertion, RViz publishing, operator confirmations and final
execution checks are unchanged.

- Every MoveIt-successful RRTConnect result is evaluated **unmodified** with
  exactly the v2 acceptance chain, and is also used as a collision-free
  **seed** for shortening (`replan_optimization.py`): collision-checked vertex
  reduction (≤ 0.01 rad), protected initial escape (20/10/30 % prefix),
  greedy farthest-visible shortcutting, the simulation's eight
  `SHORTCUT_ARCS`, bounded corner cutting. Every new straight segment is
  checked with `/check_state_validity` at ≤ 0.004 rad per joint, plus the
  simulation's FK-origin proxy floor (capped at 0.12 m). MoveIt planning
  failures (incl. move_group `ValidateSolution`) are never reused.
- A shortened path gets a conservative rest-to-rest time law (≤ 0.028 rad/s,
  ≤ 0.08 rad/s², the robot stops at every segment junction) and then faces the
  **same** checks as an unmodified candidate: timing checker, dense MoveIt
  validity (`validate_path`), upper TCP workspace, length/ratio/duration and
  FK early-escape gates. No threshold was relaxed.
- Rejections are tallied by category (`raw:planner`, `raw:local_collision`,
  `raw:timing`, `raw:workspace`, `raw:length_abs`, `raw:length_ratio`,
  `raw:duration`, `raw:fk_*`, `opt:*`, `duplicate`) and MoveIt error codes.
- After the confirmed stop a record of the exact planning problem is written to
  `~/ur5_reactive_ws/replan_records/replan_<UTC>.json` (measured stopped
  joints, goal, box) and completed with the search report.
- New planning-only executable `replan_offline` (`scripts/06_offline_replan_check.sh`)
  replays a record (or reconstructs the bent-sim problem) N times, baseline vs
  optimized. It never sends a trajectory.
- `--no-optimize` on `run_original_sim_real` reproduces the v2 ranking for comparison.

See `hardware/docs/REPLAN_v0.2_ROOT_CAUSE_AND_VALIDATION.md` for the analysis.
