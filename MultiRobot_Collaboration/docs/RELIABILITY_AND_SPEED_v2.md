# UR5 + UR7e cell v2: planning reliability, motion speed, coordination

Scope: `MultiRobot_Collaboration/` only (the real-UR5 `hardware/` project is untouched).
The scene, robot placement, blocks, virtual grasp, controllers, startup workflow,
ROS_DOMAIN_ID=47, RRTConnect, conflict detection and the local-repair concept are unchanged.

## 1. Root causes

### 1a. Unreliable nominal-conflict generation: geometry first, randomness second

**Five of the six shared vias are outside the UR7e's reach.** With the fixed, downward palm
orientation used by `solve_ik`, numerical IK on `dual_robot.urdf` gives the following:

| via | UR7e best position error | result |
|---|---|---|
| (−0.10, 0.02, 1.02) | 20 mm | unreachable |
| (−0.12, −0.03, 1.04) | 41 mm | unreachable |
| (−0.14, 0.08, 1.03) | 56 mm | unreachable |
| (−0.08, −0.02, 1.00) | 0 mm | **reachable with 0.0 cm margin, elbow 0.04 rad (stretched-arm singularity)** |
| (−0.14, −0.08, 1.06) | 64 mm | unreachable |
| (−0.16, 0.02, 1.06) | 77 mm | unreachable |

All six candidates sit on the UR5's side of the table (x < 0), 0.89–0.98 m from the UR7e
shoulder. Every run therefore depended on a single via at the edge of the UR7e workspace.
That explains the repeated "no collision-free IK" messages.

**KDL picks arbitrary IK branches near that boundary.** `solve_ik` asked KDL once, seeded
at the current state. In the saved successful run (`dual_local_repair_trajectories.json`),
the nominal UR7e goal over its drop point came back as
`[-3.17, -1.90, -1.40, -1.42, -4.71, 6.26]`. That is shoulder +π, elbow flipped, wrists
around ±2π: **8.3 rad** from the start. The repaired goal for the same palm pose was
`[-0.45, -1.24, 1.40, -1.72, -1.57, -0.45]`, only 1.0 rad away. RRTConnect then has to flip
the whole arm while carrying a box next to the other robot. That request fails often
(`RRTConnect failed (99999)` on `ur7e_unsafe_nominal_from_shared_via`; the earlier
`moveit.log` shows a 9 s "Unable to solve the planning problem"). When it does succeed, the
trajectory is long: the nominal UR7e path took **132 s**, against 35 s for the UR5.

**Coarse OMPL collision checking.** `dual_moveit.launch.py` set no
`longest_valid_segment_fraction`. OMPL's default of 0.01 × the joint-space extent
(22π ≈ 69 rad per arm) means one collision check per **≈ 0.69 rad** of an edge. Next to a
second arm and a 5 cm carried box, OMPL accepts edges that move_group's `ValidateSolution`
then rejects; MoveIt reports both cases as FAILURE (99999).

**No retries, no failure classification.** One failed request rejected a via, the same
via was never retried, and "no IK", "IK only in collision", "planner failure" and
"validation failure" all printed as `None`.

### 1b. Slow motion: the timing is set that way, not caused by the planner

- Every request used `max_velocity_scaling_factor = max_acceleration_scaling_factor = 0.10`,
  with joint limits of π rad/s and 1.0 rad/s².
- `single_goal()` then stretched every timestamp by `--scale`: 3 in the pick/place script,
  4 in the demo, and never below 2.
- The resulting effective limits were about 0.025 rad/s and 0.006 rad/s². A 7 cm lift
  therefore took 11 s.
- Trajectory duration did **not** depend on waypoint count: MoveIt TOTG computes it from
  the geometry; the waypoints are just 0.1 s resamples.

Contributing factors, measured separately:
- **Gazebo real-time factor of 65–84 %** (visible in your screencast). Wall-clock motion is
  1.2–1.5× longer than simulated time. v2 logs the RTF for every stage from `/clock`.
- **The box follower.** It spawned a blocking `gz service` CLI process per box every 0.12 s.
  This loads the CPU (part of the low RTF) and produced the
  "Gazebo pose update rejected … Service call timed out" warnings during the transfer.
- **Inter-stage overhead.** Each stage's dense collision check ran twice: once at planning
  and again identically right before execution.

### 1c. The 70.9 s coordinated transfer (decomposition of the saved successful run)

| | start delay | moving | holds | finish |
|---|---|---|---|---|
| UR5 | 15.8 s (only to make it meet the UR7e at the via) | 31.7 s | 3.6 s | 51.1 s |
| UR7e | 0 s | 37.1 s | **33.7 s** | 70.8 s |

Why the hold was so long:
- The v1 repair made the UR7e wait until the UR5 had **finished its entire transfer, plus
  1 s** (`min_hold = ur5_finish + 1 - anchor`). It did not wait just until the conflict was
  cleared.
- Both robots also moved at the 0.025 rad/s effective speed.

## 2. Changes

| File | Change |
|---|---|
| `multi_robot_shared_autonomy/scripts/coordination_utils.py` (new, ROS-free) | Joint limits from URDF; 2π-equivalent normalization (same pose, shorter path); IK branch ranking; reproducible seeds; MoveIt-code → failure class; retry schedule; joint-step-bounded combined sampling; trajectory metrics; smallest-validated-hold search; schedule breakdown; gz text helpers |
| `scripts/dual_robot_shared_pick_place.py` | Multi-seed collision-aware IK (closest valid branch, attached boxes included) with NO_IK / IK_IN_COLLISION distinction; bounded retries (5 / 10 / 15 s budgets, the second-closest branch once) for planner and validation failures; diagnostics for every request (seed, start, goal, budget, MoveIt code, class, duration, length, samples); speed profile (free 0.5 / 0.5, carrying 0.25 / 0.25, `--scale` default 1); `check_pair` sampling bounded by **0.015 rad joint displacement**, so faster motion is never checked more coarsely; a validated plan is not re-checked when the scene version and the 12-joint start are unchanged; batched, non-blocking box follower (gz-transport Python API, or one async `set_pose_vector` CLI call); per-stage planned, wall and simulated time, RTF and controller tracking error; run records in `results/runs/`; `--legacy-planning` reproduces v1 |
| `scripts/dual_conflict_local_repair_demo.py` | IK screening of all vias before any RRTConnect call; the original six are kept and four balanced vias with ≥ 4 cm reach margin for both arms are appended; ranking puts non-stretched vias first; per-via failure records (robot, segment, class); a safe nominal pair is reported as `no_nominal_conflict` and the next via is tried; repair searches the **smallest hold that passes the same coarse + fine + full combined checks** (v1 policy hold kept as fallback and upper bound); up to 3 anchors compared by makespan; schedule breakdown; `--benchmark-trials N` |
| `multi_robot_shared_autonomy/launch/dual_moveit.launch.py` | `longest_valid_segment_fraction` 0.0005 per arm (≈ 0.035 rad), 0.00025 for `both_arms` |
| `scripts/summarize_runs.py` (new) | Aggregates run and benchmark records into a before/after table |
| `tests/test_coordination_utils.py` (new) | 16 offline tests |

The commands are unchanged: `python3 start_multi_robot_sim_v2.py` and
`python3 multi_robot_shared_autonomy/scripts/dual_conflict_local_repair_demo.py --execute --ack SIMULATION_ONLY`.

## 3. Validation status

**Not yet run in Gazebo / MoveIt.** Only the following were possible in the development environment:
1. 16 unit tests of the pure logic.
2. **Stub-ROS integration.** The real patched scripts ran end to end against fake
   rclpy/MoveIt/TF/gz modules backed by an approximate model: the project URDF, capsule
   links, a numerical IK that restarts from random seeds like KDL, a toy RRTConnect with
   OMPL-style edge checks and a dense ValidateSolution, the TOTG-like limits from
   `dual_moveit.launch.py`, and instant execution.
3. The model reproduces the real v1 numbers well (via, conflict at 28.4 s vs 28.07 s real,
   hold 29.1 s vs 33.7 s, makespan 76.2 s vs 70.9 s, `ur5_approach` 20.4 s = real). That
   makes it a useful sanity check, **not** evidence of real performance.

| Metric (stub model) | v1 (legacy) | v2 |
|---|---|---|
| Complete experiments, no injected failures | 3 / 3 | 3 / 3 |
| Coordination success, 6 trials from the same post-pickup state, **20 % injected random planner failures** | **3 / 6** | **6 / 6** |
| Failed IK requests per run | 3 (every unreachable via) | 0 (screened) |
| RRTConnect failed attempts absorbed by retries (injected) | 0 retried | 6 of 6 |
| Planned single-arm motion, 14 stages total | 163.6 s | **22.7 s** |
| Mean single-arm path length (L2, joint space) | 0.70 rad | 0.59 rad |
| Coordinated transfer makespan | 76.2 s | **7.9 s** |
| Inserted coordination hold | 29.1 s | **0.3 s** (the v1 policy would have used 6.8 s) |
| UR5 artificial start delay | 15.8 s | 0.0 s (both arms reach the via at once) |
| Mean planning time per request | 0.13 s | 1.06 s (6 IK seeds; mostly stub-IK cost) |
| Tracking error, RTF | not modelled | not modelled |

## 4. How to measure on your machine (before vs after)

```bash
# Terminal 1 (fresh simulation every time)
cd ~/UR5_Reactive_Planning_GitHub_Monorepo/UR5_Reactive_Planning_Research/MultiRobot_Collaboration
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=47
python3 start_multi_robot_sim_v2.py

# Terminal 2 — A) baseline v1 behaviour (fresh sim)
python3 multi_robot_shared_autonomy/scripts/dual_conflict_local_repair_demo.py --execute --ack SIMULATION_ONLY --legacy-planning
# B) v2 (restart Terminal 1 first)
python3 multi_robot_shared_autonomy/scripts/dual_conflict_local_repair_demo.py --execute --ack SIMULATION_ONLY
# C) repeated coordination planning from ONE post-pickup state, v2 vs legacy, nothing executed in the trials
python3 multi_robot_shared_autonomy/scripts/dual_conflict_local_repair_demo.py --execute --ack SIMULATION_ONLY \
    --benchmark-trials 10 --benchmark-only
# Table over all recorded runs
python3 multi_robot_shared_autonomy/scripts/summarize_runs.py
```

Notes on comparing runs:
- The launch file change (finer OMPL checks) applies to **both** modes after you restart
  MoveIt. To measure a pure v1 baseline, run A once **before** copying the new
  `dual_moveit.launch.py`.
- If the carried box visibly lags, lower `--carry-vel-scale` / `--carry-acc-scale`
  (for example 0.15). If Gazebo's RTF stays below 0.8, the motions are fine and the
  simulator is the bottleneck. The `[TIME]` lines show planned vs wall vs simulated time.

## 5. Remaining limitations

- **Discrete collision checking:** sampled at ≤ 0.015 rad joint steps (combined, with
  ±0.15 s launch skew). MoveIt has no continuous swept-volume check through these
  services, so "0 invalid" is not a continuous-time certificate.
- **No clearance measure:** true robot-body clearance is not measured (it needs
  distance queries, which these MoveIt services do not provide).
- **Splice discontinuity:** the repair splice still starts the suffix from rest, so
  velocity is not continuous at the splice. At v2 speeds that is a short stop. Blended
  splicing would need its own validation.
- **Waypoint stops:** the 0.9 s dwell at the via (nominal only) and the stop between
  pickup stages are kept, because grasp attach/release need them.
- **OMPL randomness is not seedable** through `/plan_kinematic_path`. `--seed` controls
  only the Python-side IK seeds and candidate order; reproducibility therefore comes from
  the recorded diagnostics, not identical RRT samples.
- **Joint acceleration limit** stays at 1.0 rad/s² (from `dual_moveit.launch.py`). The UR
  datasheets give no per-joint acceleration; raise it only deliberately.
- **Different conflict location:** the v2 conflict is generated at a balanced via
  (default (0.0, −0.05, 1.0)) instead of the stretched (−0.08, −0.02, 1.0). The conflict
  is still genuine (checked, never manufactured); the original reachable via is still
  tried if the others fail.
