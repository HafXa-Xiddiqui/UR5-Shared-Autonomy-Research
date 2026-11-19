# UR5 and UR7e — Motion Planning and Shared Autonomy

Research code for **ROS 2 Jazzy / Ubuntu 24.04**. This repository has three independent tracks: a UR5 mock/simulation workflow, a two-robot UR5–UR7e Gazebo collaboration environment, and supervised real-UR5 experiments. **Start with the simulation.**

## Choose your workflow

| Folder | Purpose | Commands physical hardware? | Start here |
|---|---|---|---|
| [`simulation/`](simulation/) | Single UR5 mock motion planning, RRTConnect and local repair | No, mock-only when configured correctly | [`docs/SINGLE_ROBOT.md`](docs/SINGLE_ROBOT.md) |
| [`MultiRobot_Collaboration/`](MultiRobot_Collaboration/) | **UR5 + UR7e** pick-and-place, shared conflict prediction, localized trajectory repair | No; Gazebo only | [`docs/MULTI_ROBOT.md`](docs/MULTI_ROBOT.md) |
| [`hardware/`](hardware/) | Real UR5 driver, offline planning checks and **supervised** execution | **Yes** for designated scripts | [`docs/REAL_HARDWARE.md`](docs/REAL_HARDWARE.md) |

## New student: quick start (two terminals)

**Prerequisites:** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, UR robot descriptions/configurations, and ROS/Gazebo controllers installed. The launch scripts expect `/opt/ros/jazzy/setup.bash`. See [installation prerequisites](docs/SETUP.md). **Do not start the real-robot driver.**

**Terminal A — start Gazebo, controllers and MoveIt:**

```bash
cd MultiRobot_Collaboration
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47
python3 start_multi_robot_sim_v2.py
```

Wait for the launcher's READY confirmation before opening Terminal B.

**Terminal B — run the collaboration experiment:**

```bash
cd MultiRobot_Collaboration
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47
python3 multi_robot_shared_autonomy/scripts/dual_conflict_local_repair_demo.py --execute --ack SIMULATION_ONLY
```

The demonstration stages are: UR5 picks `box_1` → UR7e picks `box_4` → independently proposed shared transfer trajectories → simulated conflict detection → prefix-preserving trajectory repair → collision-checked coordinated transfer → placement. **The deliberately conflicting nominal plan is only evaluated, never deliberately executed.** Virtual grasp means the objects follow the grippers through commanded Gazebo pose updates; these are not physical grasp dynamics.

**Restart to rerun:** Close the experiment and simulation, restart Terminal A, then run Terminal B again. Do not re-run the whole sequence from robots already holding blocks or from a partially completed pose.

**Planning-only / inspection:** Ask the supervisor before running `--execute` in a new lab setup. The command above executes **simulated** robot joint controllers. Simulation is not a safety-certified controller for a physical robot.

## Student reading order

1. [`docs/START_HERE.md`](docs/START_HERE.md) — terminology and what to do first.
2. [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — the high-level relationship between the three tracks.
3. [`docs/MULTI_ROBOT.md`](docs/MULTI_ROBOT.md) — two-robot code walk-through, stages, and commands.
4. [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md) — evaluation criteria and repeatable experiments.
5. [`GEMINI.md`](GEMINI.md) — Gemini Pro / AI assistant repository context and ground rules.

## What is tested and what is not

The base project previously completed a full simulated two-robot collision-detection and localized-repair sequence, but also experienced stochastic failures finding valid nominal conflict plans. The later `v2` planning/speed update and `v2.1` trajectory smoothing patch are included in this archive. **Those updates have not been independently run end-to-end in Gazebo in this packaging environment**, and cannot be represented as a guaranteed stable release. See [`docs/STATUS_AND_PROVENANCE.md`](docs/STATUS_AND_PROVENANCE.md) and run tests on the target machine before relying on any result.

## Contributing and GitHub

Keep changes within the appropriate track; never make a simulation improvement implicitly alter the real hardware runner. Use feature branches and review code before merging to main. Do not upload personal calibration files, robot IP/password details, locally saved robot joint snapshots, ROS logs, videos, build outputs or compiled binaries. Read [`docs/GITHUB.md`](docs/GITHUB.md) and `.gitignore` first.

Python source and ROS/Gazebo dependencies remain as originally licensed; inspect third-party dependency terms before republication. **No robot, hardware or safety validation is implied by publishing this code.**
