# Dual-robot UR5 + UR7e simulation

## First run — two terminals

From the repository **root**, open two terminals.

**Terminal 1 (simulation):**
```bash
cd MultiRobot_Collaboration
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47
python3 start_multi_robot_sim_v2.py
```

Wait for the READY message and visual confirmation that Gazebo and MoveIt initialized. Leave it running.

**Terminal 2 (experiment):**
```bash
cd MultiRobot_Collaboration
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47
python3 multi_robot_shared_autonomy/scripts/dual_conflict_local_repair_demo.py --execute --ack SIMULATION_ONLY
```

The `--execute` command commands Gazebo simulated robot controllers, **not physical hardware**. If the student is exploring code, start by reading the Python file instead of running motion.

## Experiment stages

1. **UR5 pickup:** plan approach/pregrasp, virtual attach `box_1`, lift.
2. **UR7e pickup:** plan approach/pregrasp, virtual attach `box_4`, lift.
3. **Nominal planning:** construct complete candidate trajectories through the shared workspace.
4. **Conflict check:** evaluate both trajectories simultaneously; deliberately conflicting *nominal* plans are not executed.
5. **Repair:** preserve a usable safe prefix and replan an unsafe suffix (historically UR7e).
6. **Validate:** check joint trajectory and robot-robot / environment collisions after repairs or smoothing.
7. **Execute:** coordinate both robots and release blocks at destinations.

## What happens when it fails?

- `no collision-free IK`: the desired shared pose may be unreachable or all proposed joint states collide. See MoveIt scene and IK seeds.
- `RRTConnect failed (99999)`: inspect start/goal validity, time budget, planner configuration and randomness; do not assume the robot is broken.
- `Could not generate a verified nominal collision`: the offline benchmark couldn't construct the intended conflict. **No unsafe nominal motion should have been executed.** A clean simulator reset is needed before rerunning the task from scratch.
- `[SMOOTH] ... FALLBACK`: the modified trajectory was rejected; the original validated path was retained. Inspect the reason.
- Jerky motion: inspect trajectory timestamps/joint velocities vs Gazebo real-time factor vs virtual box update cadence. Do not solve it merely by raising velocity scale.

## Tests and benchmark

```bash
cd MultiRobot_Collaboration
python3 -m pytest -q multi_robot_shared_autonomy/tests
python3 multi_robot_shared_autonomy/scripts/summarize_runs.py
```

The tests cover Python-side utilities, not a guarantee that Gazebo starts or a full scenario completes. The summary script may require results from completed trials. Read `docs/EXPERIMENTS.md` before comparing runs.

## Related files

- `start_multi_robot_sim_v2.py` — launch orchestration
- `collaborative_robot_cell_dynamic/scripts/build_dynamic_world.py` — world and robot configuration
- `multi_robot_shared_autonomy/scripts/dual_robot_shared_pick_place.py` — pick-and-place base
- `multi_robot_shared_autonomy/scripts/dual_conflict_local_repair_demo.py` — conflict demo
- `multi_robot_shared_autonomy/scripts/coordination_utils.py` — motion/timing functions
- `multi_robot_shared_autonomy/launch/dual_moveit.launch.py` — MoveIt
- `multi_robot_shared_autonomy/config/dual_robot.urdf` and `.srdf` — combined model

The folders `collaborative_robot_cell/` and `collaborative_robot_cell_dynamic/` are different: the former is an **early/static** scene prototype, retained as useful educational code; the latter supports the dynamic two-arm experiment.
