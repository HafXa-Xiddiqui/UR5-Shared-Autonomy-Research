# Real UR5 — supervisor-only

**Physical robot motion is possible. Student onboarding must never run this track.** This code is experimental, not a safety-rated protective-stop or obstacle-avoidance system. Software cancellation is not protective stopping.

- `hardware/scripts/01_real_driver.sh` — can connect to the physical UR5, requires private calibration.
- `hardware/scripts/02_moveit_rviz.sh` — MoveIt and visualization.
- `hardware/scripts/02b_moveit_rviz_fine_collision.sh` — optional planning parameter override; ROS verification required.
- `hardware/scripts/03_build.sh` — builds the hardware workspace.
- `hardware/scripts/04_read_only_check.sh` — status check.
- `hardware/scripts/06_offline_replan_check.sh` — intended planning-only replay, inspect script before use.
- `hardware/scripts/05_supervised_real_experiment.sh` — **commands physical motion**; supervisor-authorized and physically reviewed only.

See `hardware/README.md` and `hardware/docs/REPLAN_v0.2_ROOT_CAUSE_AND_VALIDATION.md` for original assumptions. Real robot IP and its robot-specific calibration file belong in local configuration, not GitHub. Controller configuration, calibration, approved workspace and current hardware state must be verified independently.

The full stop at ~22%, virtual obstacle insertion, optimizer and replanning loop were previously reported to work at least once with the physical robot, but v0.2 optimization/launch overrides were not live validated as part of this repository packaging. Never present the source code itself as hardware certification.

For a supervisor-managed hardware session, set `export UR5_ROBOT_IP=<private_robot_ip>` locally (not in tracked files); the driver refuses to run if it is absent.
