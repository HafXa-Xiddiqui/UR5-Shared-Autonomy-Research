# Collaborative Robot Cell — Visual Home-Pose Fix

This generates one Gazebo Harmonic scene with UR5 on the left, UR7e on the right, central table, six movable boxes, and a basic two-finger open gripper on each arm.

The arms use real UR meshes. The desired home rotations are baked into the URDF joint origins before SDF conversion, preserving Gazebo frame relationships (including `relative_to`). The robots are static only for visual scene verification. Grippers are static geometry, NOT Robotiq models, and are NOT controllable.

This is a visual layout milestone, not a robot controller setup. Real pick-and-place will require dynamic joint models, controllers, actuated grippers, and a grasping mechanism.

## Usage
Close the previous Gazebo instance, then from this folder:

```bash
chmod +x launch_scene.sh
./launch_scene.sh
```

For a validation/build-only run:

```bash
./launch_scene.sh --build-only
```

If you previously extracted into `collaborative_robot_cell/collaborative_robot_cell`, unpack this zip at the `multi_robot_ws` level so the fresh folder is `multi_robot_ws/collaborative_robot_cell`.
