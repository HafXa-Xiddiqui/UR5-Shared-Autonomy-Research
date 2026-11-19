# Repository instructions for Gemini Pro

Use this file as persistent project context. The human student should read `README.md` first. When a student asks about the project, explain concepts in plain language before introducing ROS implementation details.

## Mission and boundaries

- **The research objective:** two-arm/shared-workspace autonomy, where Robot 1 (UR5) and Robot 2 (UR7e) propose trajectories, identify possible shared-workspace conflicts, locally repair unsafe trajectory sections, and execute only validated coordinated motion.
- There are **three separate workflows**: `simulation/` for the single-UR5 mock simulation, `MultiRobot_Collaboration/` for the Gazebo two-arm simulation, and `hardware/` for a physical UR5. Never conflate their controller names, launch commands or ROS domains.
- **Student default:** use ONLY `MultiRobot_Collaboration/` with `ROS_DOMAIN_ID=47`. Real hardware must never be started or controlled as part of ordinary student onboarding.
- Confirm claims against source: don't assume README examples describe all later local edits. If you cannot access the actual code/logs, say so; request the relevant file instead of inventing methods or results.

## Start points

- Top-level `README.md`, `docs/START_HERE.md`, `docs/MULTI_ROBOT.md`, `docs/ARCHITECTURE.md`.
- Launch: `MultiRobot_Collaboration/start_multi_robot_sim_v2.py`
- Core task implementation: `MultiRobot_Collaboration/multi_robot_shared_autonomy/scripts/dual_robot_shared_pick_place.py`
- Conflict demo: `MultiRobot_Collaboration/multi_robot_shared_autonomy/scripts/dual_conflict_local_repair_demo.py`
- Time, coordination and trajectory utilities: `MultiRobot_Collaboration/multi_robot_shared_autonomy/scripts/coordination_utils.py`
- Scene generation: `MultiRobot_Collaboration/collaborative_robot_cell_dynamic/scripts/build_dynamic_world.py`
- MoveIt config: `MultiRobot_Collaboration/multi_robot_shared_autonomy/launch/dual_moveit.launch.py`
- Robot descriptions: `MultiRobot_Collaboration/multi_robot_shared_autonomy/config/dual_robot.urdf`, `dual_robot.srdf`

## Concepts to explain accurately

- **RRTConnect** searches a collision-free single-robot path in robot joint space. It is not an optimizer and its random sampling can create different paths across runs.
- **IK** maps a desired gripper pose to joint angles; a Cartesian waypoint can fail due to reachability or collision even if it looks visually close.
- **Nominal conflict** is deliberately constructed *offline* for the research benchmark; it is never intended for execution.
- **Collision checking** samples robot configurations in the shared workspace; zero invalid samples is evidence of passing the chosen resolution, not a proof of mathematical collision freedom.
- **Localized repair** aims to keep an accepted trajectory prefix and repair the rest (previously a RRTConnect-based suffix repair of UR7e).
- **Virtual grasp** attaches the box in MoveIt and moves the Gazebo box by software. It is not a validated grasp-force simulation.
- **v2 and v2.1 changes:** bounded planner retries, expanded nominal-candidate search, timing/coordination changes, denser trajectory interpolation and revalidation. Their full-system Gazebo behavior remains to be verified by students.

## Student support rules

1. Always state which directory and terminal a command belongs in, and whether it moves simulation or physical hardware.
2. For debugging, read the current launcher, the relevant source and the exact terminal traceback first. Separate IK failure, planner failure, collision validation failure, controller tracking error and Gazebo real-time performance.
3. Keep changes minimal, add a test, preserve the original working scenario and rerun from a clean simulated state after each failed demonstration.
4. For any trajectory optimization, recheck collision validity, robot joint limits, attached objects, inter-robot distances, schedule offsets and end-state errors after retiming/smoothing.
5. Do not report stub/mock or approximate-model tests as Gazebo/ROS/real-robot results.
6. The single-arm mock and real-UR5 experiments are independent; changes to `hardware/` require explicit supervisor review and staged operator approvals. No bypassing safety gates, emergency stops or physical trajectory inspection.
7. Never write robot network addresses, passwords, private calibration data or experiment participants' personal information into tracked files.

## Example questions a student can ask you

- “Explain what each stage of `dual_robot_shared_pick_place.py` does, with line references.”
- “Why is collision detection different from RRTConnect trajectory planning?”
- “Show the exact source function that handles the collision and the localized repair.”
- “Help me classify this ROS error log without changing the hardware project.”
- “How do I compare the v2 planning strategy with the original baseline fairly?”
- “What should be measured for shared autonomy and mutual trajectory awareness?”

## Research extensions

Student work can study shared workspaces, task allocation, shared goal reasoning, coordinated timing, local repair quality, success rates and recovery from planning failure. The baseline currently demonstrates an offline conflict/replanning architecture; **do not label it fully autonomous online coordination unless the current code supports that behavior.**
