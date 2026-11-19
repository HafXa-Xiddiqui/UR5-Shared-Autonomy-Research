# Reproducible experiments and evaluation

The baseline is a **collision-aware, prefix-preserving local repair** benchmark, not proof of learning-based autonomy. Use repeated trials and record both successes and failed attempts.

## Suggested evaluation criteria

| Criterion | Measurement |
|---|---|
| Planning reliability | successful full trials / attempted clean-reset trials |
| IK and planner failures | count by failure category, including invalid start/goal |
| Planning computation | planning time per robot/stage and repair planning time |
| Path quality | L2 joint-path length, consistently calculated |
| Collision checking | number of checked joint states, invalid samples and minimum relevant clearance |
| Repair locality | preserved original waypoints/prefix duration and modified suffix length |
| Execution duration | actual simulated seconds and wall-clock seconds separately |
| Coordination cost | waiting/pause duration and makespan of shared stage |
| Tracking | joint and palm position errors after each stage |
| Smoothness | peak joint velocity, acceleration and estimated jerk from measured joint states |
| Runtime performance | Gazebo real-time factor and simulation-clock jitter |

## Fair comparison

- Use identical scene geometry, attached objects, start/goal, robot joint limits and collision-check resolution.
- Use matched random seeds where supported; otherwise report seed and multiple repeats.
- Reset both robots and objects between trials.
- Compare **baseline, v2 speed/planning, and v2.1 smoothing** using source revision IDs, not just names.
- A recorded 0 invalid sampled states means passing that sampling resolution, not continuous mathematical safety.
- A nominal trajectory intentionally constructed to collide should be collision-checked **offline only**.

## Example experiment log

Track `timestamp`, `git_commit`, `seed`, `scene_hash`, `run_success`, `failure_stage`, `planner_failures`, `ik_failures`, `nominal_invalid_samples`, `repair_type`, `retained_prefix`, `joint_path_length_rad`, `planning_s`, `execution_sim_s`, `execution_wall_s`, `wait_s`, `tracking_max_rad`, `gazebo_rtf`.

`python3 MultiRobot_Collaboration/multi_robot_shared_autonomy/scripts/summarize_runs.py` generates a summary from whatever completed records its implementation supports. Do not invent values if runs have not been recorded.
