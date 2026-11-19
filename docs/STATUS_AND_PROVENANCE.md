# Code provenance and validation scope (2026-11-18)

## Source packages merged

1. `UR5_Reactive_Planning_GitHub_Monorepo(1).zip`: foundational hardware, single-UR5 mock and multi-robot scene and scripts.
2. `UR5_replan_v0.2_hardware_patch.zip`: real-UR5 *post-stop planning* optimizer, scripts and tests. Does **not** change the physical driver or bypass operator confirmation.
3. `MultiRobot_v2_reliability_speed.zip`: two-robot planning robustness, retiming, coordination, utilities, tests and MoveIt configuration.
4. `MultiRobot_v2_1_smoothing_patch.zip`: overlays `coordination_utils.py`, `dual_robot_shared_pick_place.py` and adds smoothing tests.

Applied in that order. The late patch's files replace earlier versions with the same relative path. The merged runtime directories retain their original names, so existing Python launchers can locate their dependencies.

## Cleanup

Removed ROS build/install/log folders, Python bytecode, prior static scene backup copies, duplicate nested static scene, `multi_robot_ws` legacy duplicates, historical `.bak`/`_backup` scripts, and old run-specific JSON results. Kept the dynamic scene, generation sources and a single static scene prototype for learning.

## Validation boundaries

- The merged Python source was syntax-compiled in a non-ROS environment.
- Unit tests may be run on this machine without ROS only where explicitly pure Python. Full ROS/Gazebo integration **has not been executed here**.
- Source patches come from different development moments; the real hardware patch may not match additional local laptop edits made after the uploaded archive. Review diffs before overwriting an actively developed checkout.
- The v2.1 smoothing update was designed to revalidate changed trajectories; that is not a substitute for checking on the actual MoveIt and Gazebo setup.
- Real UR5 motion must remain physically supervised with independent safety protections.
