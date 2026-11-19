# Post-stop replanning v0.2: root cause, changes, validation

Scope: only the post-stop RRTConnect replanning of `ur5_sim_exact_real_run`
(stop → virtual box → replan → continue). The driver, controller, return-to-start,
goal/blocker selection, 22 % event, cancel/stop checks, box insertion, RViz and
operator confirmations are unchanged.

## 1. Root cause

The hardware search failed for **two compounding reasons**. Neither is "too few
attempts", so going from 10 to 30 attempts could not fix it.

### 1a. OMPL checks edges far too coarsely for a 5.5 cm box → planning failures and survivor bias

* `scripts/02_moveit_rviz.sh` launches the stock Jazzy `ur_moveit_config`. Its
  `ompl_planning.yaml` defines no planner configs and no `ur_manipulator`
  group parameters. MoveIt adds the generic `ompl_defaults.yaml` configs,
  whose names are `RRTConnect`, `RRTstar`, … . **`RRTConnectkConfigDefault`
  (requested by `scenario.plan()`) does not exist**, so move_group logs
  *"Cannot find planning configuration for group 'ur_manipulator' using planner
  'RRTConnectkConfigDefault'. Will use defaults instead."* and uses the group
  default, `geometric::RRTConnect`. It is still RRTConnect, but it gets no
  `longest_valid_segment_fraction`.
* OMPL's default `longest_valid_segment_fraction` is 0.01 of the state space's
  maximum extent. With the UR5 limits (±2π, elbow ±π) and MoveIt's L1 joint
  distance, the extent is 4π+4π+2π+3·4π = 22π ≈ 69.1 rad. So **OMPL
  collision-checks a tree edge or shortcut only every ≈ 0.69 joint-rad**. A
  1.3 rad shortcut gets about two interior checks. The wrist can move tens of
  centimetres between checks; the box is 5.5 cm.
* Check this on your installation (the binary package can differ from the
  Jazzy branch I read). With MoveIt running:
  `ros2 param get /move_group ompl.ur_manipulator.longest_valid_segment_fraction`
  (expected: parameter not set, so OMPL's default applies), and
  `ros2 param list /move_group | grep -i "ompl\.ur_manipulator"`. The
  move_group terminal should also show the "Cannot find planning
  configuration" warning on every planning request.
* Effect 1, **planning failure**: RRTConnect plus OMPL simplification produce
  edges through the box. The time-parameterized trajectory (~0.1 s samples) is
  then caught by move_group's `ValidateSolution` → *"Computed path is not
  valid. Invalid states [644 645 646] out of 694"* → code 99999. Three
  consecutive invalid samples out of 694 is a ~0.3 s clip, exactly the
  signature of a long coarse-checked edge grazing the box.
* Effect 2, **survivor bias toward long paths**: the virtual box is placed *on*
  the original path, and the stop is on that same path. So every short
  candidate must pass close to the box, and at 0.69 rad resolution OMPL cannot
  tell "just past the box" from "through the box". The short candidates are
  disproportionately the ones that fail validation. The candidates that survive
  are mostly those whose detour happened to keep away from the box. OMPL's
  simplifier works locally (`reduceVertices`/`shortcutPath` with range ratio
  0.33), so it rarely removes a large out-and-back excursion of a wrist joint
  in such a detour. In the L1 metric, each excursion costs twice its amplitude.
  This is how 5–6 rad candidates arise against a 1.32 rad direct distance.

### 1b. The hardware acceptance envelope is much stricter than the simulation's

| | simulation (`clearance.py`) | hardware v2 (`runner.py`) |
|---|---|---|
| length metric | **L2** joint distance | **L1** (sum of joint changes) |
| absolute cap | 6.5 rad (L2) | 6.5 rad (L1, stricter) |
| relative cap | 4.0 × shortest *clearance-qualified candidate* | **3.0 × direct L1 distance** stop→goal |
| duration | — | 180 s nominal, but **120 s actually binding** (see below) |

With direct = 1.32 rad, the effective cap is min(6.5, 3.96) = **3.96 rad**.
Candidates of 5.65 and 5.97 rad (L1) fail this cap, but they could have been
eligible under the simulation's rules. The simulation's success therefore does
not carry over to the hardware gates. v0.2 does **not** relax the cap; it
shortens paths so that they satisfy it.

`MAX_REPLAN_DURATION_S = 180` never takes effect.
`check_return_trajectory_timing()` / `retime_small_return_trajectory()` reject
anything above `MAX_RETURN_DURATION = 120 s` earlier, with the message
*"Retime: required duration … exceeds cap"*. v0.2 reports these as `timing`.
The value was left unchanged.

### 1c. Why 3.02 rad once and then 5–6 rad repeatedly

The successful run logged **"1 eligible"**, so only one candidate passed. The
goal is deterministic (offset #1, the first valid one), and so is the blocker,
given an almost straight original path. The planning problem was therefore
very likely the same in every run. The only difference was the stochastic
draw. In the offline model (§3), about 3 % of attempts produce an eligible
unmodified path. That gives a 27 % chance of ≥ 1 eligible in 10 attempts and
61 % in 30: a single success, followed by repeated failures, is the expected
pattern. The v0.2 log line now also prints the blocker fraction, and the record
stores the whole problem, so whether two runs posed the same problem can now be
checked directly.

### 1d. The failure modes, kept separate (v0.2 tally names)

| category | where | typical cause here |
|---|---|---|
| `raw:planner` (code, e.g. 99999) | move_group (OMPL or `ValidateSolution`) | coarse OMPL edge checks (1a) |
| `raw:local_collision` | runner `validate_path`, 0.008 rad samples | rare after `ValidateSolution` |
| `raw:timing` | 120 s cap / timing checker | long detours (Linf travel > ~3.5 rad) |
| `raw:workspace` | upper TCP box | detours dipping below z = min_z or outside ±1 m |
| `raw:length_abs` / `raw:length_ratio` / `raw:duration` | v2 gates | 1a + 1b |
| `raw:fk_start/early_min/path_min/early_gain/early_dip` | FK-origin heuristic | first 20 % approaches the box |
| `opt:*` | same chain, applied to the shortened path | — |
| `opt:seed_sliver` | optimizer's 0.004 rad re-check | seed has a thin collision between 0.008 rad samples |
| `duplicate` | similarity to an earlier candidate | — |

Separate finding: in the model, MoveIt-style dense checking at 0.008–0.01 rad
sometimes accepts paths with thin collision slivers (< 0.008 rad wide) that a
0.001 rad check finds. The v2 acceptance chain has the same limit. The
optimizer refuses to carry such a piece into its output (`opt:seed_sliver`),
but the unmodified-candidate path was deliberately left as in v2.

## 2. Changes (v0.2)

* `replan_optimization.py` (new, ROS-free). Proposal pipeline for each
  MoveIt-successful seed:
  1. Collision-checked vertex reduction (≤ 0.01 rad deviation; removes the
     hundreds of time-parameterization waypoints).
  2. A protected prefix of 20 %, 10 % or 30 % (the simulation protected 20 %).
  3. Greedy farthest-visible shortcutting.
  4. The simulation's eight `SHORTCUT_ARCS`.
  5. Bounded corner cutting.
  6. A final verification that every output segment was checked.

  Every new segment is checked with `/check_state_validity` at ≤ 0.004 rad per
  joint. It must also keep the FK-origin proxy ≥ the simulation's bounded floor
  `max(5 cm, min(7 cm, b), min(12 cm, 0.65 b))`, where b is the seed's minimum
  proxy (the 12 cm cap is a documented hardware deviation). There is no blind
  straight-line replacement.
* Time law: rest-to-rest along each straight segment, with half-sine
  acceleration ramps, ≤ 0.028 rad/s and ≤ 0.08 rad/s². These are below the
  checker's 0.03 rad/s, 0.04 rad/s and 0.12 rad/s² limits. The robot stops at
  each segment junction (typically 3–8 segments), so the executed path is
  exactly the checked polyline.
* `runner.py`: categorized evaluation, seeds above 6.5 rad allowed as seeds
  only, optimization per attempt, the unchanged v2 ranking, the simulation stop
  rule (≥ 6 attempts and ≥ 2 eligible, checked after every attempt), a
  wall-clock budget, a replan record JSON, and `--no-optimize`.
* `replan_offline.py` and `scripts/06_offline_replan_check.sh`: a planning-only
  replay (record or reconstruct).
* `launch/ur_moveit_fine_collision.launch.py` and
  `scripts/02b_moveit_rviz_fine_collision.sh` (optional): the stock MoveIt
  launch with `ompl.ur_manipulator.longest_valid_segment_fraction = 0.0005`
  (about 0.035 rad L1). Planning-side only.

Not changed: every threshold, the obstacle, the goal candidates, the stop
trigger, `scenario.py`, `logic.py`, `ur5_real_return_start`, and scripts
01–05.

## 3. Evidence from an offline model (approximate, not the real geometry)

The model uses UR5 DH kinematics, capsule links and the same box selection rule
(5.5 cm at the wrist_3 origin, 50 % of the original path, stop at 22 %). It runs
a Python RRTConnect and an OMPL-like simplifier with the discrete motion
validator, and a dense 0.008 rad check stands in for `ValidateSolution` plus
`validate_path`. The gates are the same as on hardware. The figures below are
160 planning requests per column (4 seeds × 40).

| | edge check 0.69 rad (stock) | edge check 0.035 rad (02b) |
|---|---|---|
| planner output collides at dense check | 43 (27 %) | **1 (0.6 %)** |
| outside upper TCP workspace | 47 | 52 |
| median L1 of collision-free, in-workspace outputs | 6.3 rad | 5.0 rad |
| eligible **unmodified** (v2) | 5 (3.1 %) | 13 (8.1 %) |
| eligible **after v0.2 optimization** | **32 (20.0 %)** | **41 (25.6 %)** |
| P(≥ 1 eligible in 30 attempts), v2 → v0.2 | 61 % → 99.9 % | 92 % → ≈ 100 % |
| optimized eligible length, median (range) | 2.7 (1.9–3.95) rad | 2.6 (1.8–3.9) rad |
| optimized planned duration, median | 37 s | 40 s |

Running the real `runner.py` code against stub ROS and the same model gave the
following. Stock resolution, unchanged v2 search: 0/30 eligible on one seed and
1/30 on another, which reproduces the reported failure. v0.2: an eligible
2.3–2.9 rad path after 6–7 attempts. The remaining rejections of optimized
proposals are mostly the FK early-escape gate. That gate was left untouched.

These numbers are qualitative evidence for the mechanism. Real rates must be
measured with `replan_offline` on the real MoveIt scene.

## 4. Validation procedure (planning only first)

1. Build and run the unit tests (§ README). Passing tests prove code paths, not
   safe motion.
2. Terminal 1: driver (`01`). Terminal 2: MoveIt (`02`, stock). Terminal 3:
   `bash scripts/06_offline_replan_check.sh --reconstruct --start bent-sim --trials 10 --save-record ~/ur5_reactive_ws/replan_records/reconstructed_bent_sim.json`.
   This sends no motion. Compare `OFFLINE SUMMARY [baseline]` with
   `[optimized]`, and read the tallies.
3. Optional: restart Terminal 2 with `02b`, verify the parameter, then rerun
   with `--record …/reconstructed_bent_sim.json` (the same problem). Expect far
   fewer `raw:planner` rejections.
4. Review the published path in RViz (`--hold-s 60`). The robot comes to rest
   at each segment junction.
5. Only then: `05_supervised_real_experiment.sh bent-sim`, with all operator
   confirmations. After the stop, a record of the measured stop is written. If
   the search fails, the robot stays stopped; replay that record with `06` to
   analyze it without motion.

Suggested acceptance before hardware motion: the optimized search succeeds in
at least 9 of 10 offline trials on the reconstructed problem, and the selected
path looks reasonable in RViz.

## 5. Limitations

* Collision validity is checked at discrete samples (≤ 0.004 rad for new
  segments, 0.008 rad for the final trajectory), as in v2. This is not
  continuous collision checking. The FK-origin proxy is a heuristic, not body
  clearance.
* Stop-at-junction timing looks segmented in video. It is deliberately
  conservative. Blended timing would need its own validation.
* The optimizer adds service calls (typically 1–3 k per attempt). The total
  search is bounded (900 s wall clock and 6000 calls per proposal).
* Software cancel is not a safety-rated stop. Operator review and approval
  remain mandatory before every motion.
