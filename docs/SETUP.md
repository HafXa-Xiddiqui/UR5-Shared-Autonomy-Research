# Requirements and environment setup

**Target platform (as used by this project):** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, `ur_robot_driver` / `ur_moveit_config`, `ros2_control`, `gz_ros2_control`, UR descriptions, RViz, KDL and Python 3.12. This repository does not vendor these packages.

Install ROS 2 Jazzy and the relevant Gazebo/MoveIt/UR packages through their maintained upstream installation instructions for Ubuntu 24.04. Because some UR packages and Gazebo integrations vary across distributions, inspect missing-package errors against the current source rather than relying on guessed apt package names.

### Check prerequisites

```bash
source /opt/ros/jazzy/setup.bash
ros2 --version        # may be unsupported on some ros2cli builds; `ros2 pkg list` is safer
ros2 pkg list | grep -E 'moveit|ur_robot_driver|ur_moveit_config|ros_gz|gz_ros2_control'
gz sim --help
python3 -m pytest --version
```

The simulator launcher may generate combined URDF, SDF and MoveIt description files on your workstation. Those files are source-dependent and should be regenerated if the installed UR robot descriptions change.

### ROS domains

- Simulations: `export ROS_DOMAIN_ID=47`.
- Real hardware: `export ROS_DOMAIN_ID=0` in the supervised hardware environment.

Different domain IDs reduce accidental ROS discovery overlap; they do **not** replace physical network isolation, controller guards or safety procedures.

### Troubleshooting

- `ModuleNotFoundError`: verify source and Python environment in the relevant workspace.
- Missing `dual_robot.urdf`: combined description generation or archive integrity issue; inspect `create_moveit_description.py` and `config/`.
- `MoveIt service unavailable`: allow launcher readiness checks to complete and ensure domain ID matches.
- `RRTConnect failed`: check start/goal/IK/collision planning diagnostics, not only timeouts.
- Low Gazebo real-time factor: inspect machine CPU/GPU load before changing trajectory timing.
