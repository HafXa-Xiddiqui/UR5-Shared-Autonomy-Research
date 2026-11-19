# Single UR5 mock simulation

This is the original single-robot motion-planning track, **not** the dual-arm Gazebo project. Keep its workspace separate from hardware and other ROS controller managers.

1. Read `simulation/README.md` and identify the three terminal scripts inside `simulation/scripts/`.
2. Verify any `use_mock_hardware` flags in the scripts before starting (the included baseline is mock-only).
3. Start each terminal in the documented order with ROS domain 47 and no active physical driver.
4. Observe the RRTConnect trajectory, virtual obstacle insertion, software cancel and replanning in the simulation.

This folder deliberately retains its original scripts and ROS package names to avoid breaking the baseline. Do not apply hardware motion commands from `hardware/` to it.
