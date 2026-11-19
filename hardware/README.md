# UR5 Reactive Planning — real-hardware experimental workspace

**EXPERIMENTAL; physical robot motion possible. Not safety-rated.** Based on the previous `UR5_Original_Simulation_REAL_RUN_RETURN_CHECK_FIX.zip` plus the existing `ur5_real_return_start` dependency. No full dynamic stop/replan/continue experiment has been proven on live hardware. The old small-motion RRTConnect execution and supervised return to `bent-sim` were exercised in the lab, but those results **do not** validate the full virtual-obstacle experiment.

## What is inside

- `src/ur5_real_return_start`: the original verified small-return utility; its saved-target file is **not** distributed here because it is specific to your robot and workspace.
- `src/ur5_sim_exact_real_run`: adapts the original v1.8.1 full-size joint goals, MoveIt planning and virtual obstacle scenario to the real UR5. Uses the **scaled trajectory controller**, not mock Servo JointJog. It plans initialization from live joints, requires operator confirmation per stage, requests software cancel around 22% of the trajectory, verifies stopped motion, adds a **virtual** obstacle, replans and requires another confirmation to continue.
- `scripts/`: explicit commands for each terminal. No driver automatically launches another driver.

## Important update: initial start and slow physical movement

- `--start bent-sim`: **exact original simulation joint starting pose** (0, -1.2, +1.1, -1.5, -1.2, 0). This can be more than **2 rad** away from the live robot pose. A long physical move is normal if that is the selected route. At 11% pendant speed a nominal 69-second plan can take several minutes (potentially ~10 minutes); the duration is only an illustration, not a prediction.
- `--start real-snapshot`: explicitly selects the other original mock pose from v1.8.1, not the stored frozen `real_start_candidate.json`.
- `--start auto`: **hardware convenience change** — tries the nearer valid original pose first by maximum live joint difference. **This does not guarantee the same start as the successful mock run.** For reproducibility of the original `bent-sim` experiment use `--start bent-sim`.
- Every 15 seconds during a long stage-1/3 move, the code now prints **live measured max joint error to target**, plus elapsed wall-clock seconds. This is a status report only, NOT an estimated time-to-completion, control or speed change.
- The earlier return path revalidation fix remains: 12 joint-rad path envelope *only* for return to the simulation start; 6.5 joint-rad for main goal and replan. All existing sampled collision, hardware, and operator confirmation checks are preserved.

### No forced speed-up

Changing the robot's pendant speed, motion safety limits, or its generated trajectory to force faster movement is **not** part of this patch. Using the nearer *valid* preset when `--start auto` can reduce initial joint distance but alters the reproduction scenario. Do not increase pendant speed just to finish sooner.

## Terminal-by-terminal instructions (Ubuntu 24.04, ROS 2 Jazzy)

Use a **separate** workspace from simulation. The ROS domain must not overlap the simulation workspace (simulation uses 47). Here the scripts use the default domain 0 unless you set `ROS_DOMAIN_ID` beforehand. Avoid running two driver instances.

Open folder `hardware/` in VS Code, then open four terminals.

**Terminal 1 — Real UR5 driver (leave open):**

```bash
bash scripts/01_real_driver.sh
```

The script sets `use_mock_hardware:=false`, robot IP from private `UR5_ROBOT_IP` environment variable, `headless_mode:=true`, the real calibration file and `scaled_joint_trajectory_controller`. The calibration YAML is **NOT included** in GitHub. Make sure the driver's output confirms robot-specific calibration; no mismatch is acceptable. `headless_mode:=true` can start the external control script on the robot; this mode working in your previous session does not mean it is safety-rated.

**Terminal 2 — MoveIt + RViz (leave open):**

```bash
bash scripts/02_moveit_rviz.sh
```

*Optional (recommended, planning-side only):* `bash scripts/02b_moveit_rviz_fine_collision.sh` launches the same MoveIt + RViz with a finer OMPL edge collision-check resolution (`ompl.ur_manipulator.longest_valid_segment_fraction=0.0005` instead of OMPL's default 0.01, i.e. ~0.035 instead of ~0.69 joint-rad). Verify with `ros2 param get /move_group ompl.ur_manipulator.longest_valid_segment_fraction`. See `docs/REPLAN_v0.2_ROOT_CAUSE_AND_VALIDATION.md`.

**Terminal 3 — Build + check (run once):**

```bash
bash scripts/03_build.sh
bash scripts/04_read_only_check.sh
```

Check real hardware interface, active scaled trajectory controller, `program_running=True`, valid calibration, fresh joint states, correct MoveIt planning scene and no active competing robot controller. These checks are necessary, **not sufficient** for safe motion.

**Terminal 4a — Planning-only replan check (no motion, run before hardware motion):**

```bash
bash scripts/06_offline_replan_check.sh --reconstruct --start bent-sim --trials 10 \
  --save-record ~/ur5_reactive_ws/replan_records/reconstructed_bent_sim.json
# after a real run, replay its exact measured stop instead:
bash scripts/06_offline_replan_check.sh --record ~/ur5_reactive_ws/replan_records/replan_<UTC>.json --trials 10
```

Inserts the same virtual box into the live planning scene, runs the post-stop search N times with and without the v0.2 optimization, prints success rate and a per-category rejection tally, writes `~/ur5_reactive_ws/replan_offline/offline_<UTC>.json`, and publishes the shortest accepted path to RViz (`--hold-s 60` keeps the box visible while you review). It never sends a trajectory to any controller.

**Terminal 4 — Explicit supervised experimental execution:**

```bash
# Matches the original bent-sim starting pose explicitly:
bash scripts/05_supervised_real_experiment.sh bent-sim
```

This asks for an initial warning acknowledgement before invoking the actual experimental program, which itself requires independent typed confirmations for initial motion, original RRTConnect trajectory, and replanned continuation. **Do not confirm** any physical movement unless you have inspected the complete *current* planned path in RViz and physically evaluated the entire swept volume, current tool, fixtures, calibration and collision model. Speed scaling is not a substitute for collision avoidance. Keep the robot supervised with its emergency stop reachable.

To choose a nearer valid preset instead of reproducing `bent-sim`:

```bash
bash scripts/05_supervised_real_experiment.sh auto
```

If the observed robot movement is unexpected or unsafe, stop it with the appropriate physical protective stop; software cancellation is not a safety-rated stop. This program has not been live-validated for reliable stop-and-replan behavior.

## Tests (offline, ROS 2 not required for pure helpers)

```bash
python3 -m unittest discover -s src/ur5_sim_exact_real_run/tests -p 'test_*.py' -v
python3 -m unittest discover -s src/ur5_real_return_start/tests -p 'test_*.py' -v
```

`test_replan_search_stubbed.py` runs the real post-stop search code against stub ROS modules and an approximate pure-Python UR5 model (subprocess; no ROS needed). It checks code paths, not real geometry.

`ur5_real_return_start` tests may depend on ROS setup or package import rules; run in a sourced ROS environment if necessary. Do not confuse offline test passes with live hardware validation.

## Research usage

Record start preset, goal ID, planner parameters, planned and executed durations, actual joint state traces, stop status, virtual obstacle placement, replanned path and outcome (success/failure). Do **not** claim sensor-based obstacle detection, dynamic avoidance, safety-rated stop, or a hardware test until supported by an actual recorded physical experiment. See `../research/README.md`.
