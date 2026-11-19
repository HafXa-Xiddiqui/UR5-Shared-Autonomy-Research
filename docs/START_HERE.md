# Start here — for students

You do **not** need real UR5 hardware for the shared-autonomy simulation.

**Goal:** Understand how two robots sharing a work area can plan independent movements, detect an unsafe overlap and repair one trajectory before coordinated execution.

## Minimal setup

1. Install Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2 and the relevant UR/Gazebo ROS packages. See `SETUP.md`.
2. Clone/download this repository and open a terminal at its root.
3. Follow `MULTI_ROBOT.md` to run the two-arm simulation in two terminals.
4. Run and read the tests in `MultiRobot_Collaboration/multi_robot_shared_autonomy/tests/`.
5. Read `GEMINI.md` with Gemini Pro and ask it to explain a file **using the actual code**.

## Vocabulary

- **Joint configuration (`q`):** one angular value per robot joint.
- **Forward kinematics (FK):** joint angles → where the robot links and gripper are.
- **Inverse kinematics (IK):** requested gripper pose → candidate joint angles.
- **RRTConnect:** rapid randomized path search between valid configurations.
- **MoveIt planning scene:** collision geometry of robots, table and attached blocks.
- **Nominal trajectory:** each robot's independently proposed plan before coordinating.
- **Conflict:** unsafe combined joint states if the nominal plans were run together.
- **Local repair:** retain a safe prefix and replan or reschedule the problematic portion.
- **Virtual grasp:** software-followed object, not a physically simulated grasp.

## Learning path

**First session:** launch the scene, find the robots and blocks, study the initial pick/attach/lift code.

**Second session:** trace the nominal planning, shared collision checking, RRT suffix repair and final validation.

**Third session:** gather repeated-run success rates and timing metrics; propose one measured improvement.

Never assume that faster movement means better coordination: compare joint limits, time parameterization, collision checking, and real-time factor.
