UR5 + UR7e Gazebo — pick-and-place baseline (simulation only)
15 November 2026

What is included:
  - start_multi_robot_sim_v2.py
      Starts the original Gazebo cell, controllers, combined joint states,
      global dual_robot_state_publisher, MoveIt, and scene import.
      It does NOT change the original start_multi_robot_sim.py.
  - multi_robot_shared_autonomy/scripts/ur5_pick_place.py
      RRTConnect approach -> pregrasp -> virtual grip -> lift -> transfer ->
      place -> release -> retreat; UR7e held stationary.
      Dry-run by default. --execute --ack SIMULATION_ONLY to command Gazebo.

Unpack in the existing MultiRobot_Collaboration directory:
  cd ~/UR5_Reactive_Planning_GitHub_Monorepo/UR5_Reactive_Planning_Research/MultiRobot_Collaboration
  unzip -o ~/Downloads/UR5_PickPlace_Baseline.zip

TERMINAL 1 (after laptop restart):
  source /opt/ros/jazzy/setup.bash
  export ROS_DOMAIN_ID=47
  python3 start_multi_robot_sim_v2.py

Wait for 'READY'. Keep terminal running.
Do not start a second Gazebo/MoveIt/global TF publisher.

TERMINAL 2:
  source /opt/ros/jazzy/setup.bash
  export ROS_DOMAIN_ID=47
  cd ~/UR5_Reactive_Planning_GitHub_Monorepo/UR5_Reactive_Planning_Research/MultiRobot_Collaboration
  python3 multi_robot_shared_autonomy/scripts/ur5_pick_place.py

If the planning-only preflight passes, and Gazebo is clear:
  python3 multi_robot_shared_autonomy/scripts/ur5_pick_place.py --execute --ack SIMULATION_ONLY

Task: box_1 (-0.35, -0.20, 0.775) to (-0.18, -0.30, 0.775), 5 cm cube.
Result report: multi_robot_shared_autonomy/results/ur5_box1_pick_place_report.json

Notes:
* This is a VIRTUAL grasp with fixed-open fingers, and 'gz set_pose' repeatedly
  moves the box to follow the palm. There is no physical grasp constraint.
  The dynamic box may wobble or sag between pose updates under gravity.
* Dry-run verifies only approach + near-grasp. Later phases are planned and
  validated immediately before their execution, and can still fail safely.
* The first 7 cm lift uses the world-box collision scene rather than an
  attached-object model; carried object geometry is not fully checked for
  that initial segment. After it, MoveIt attaches the cube to UR5's palm.
* Collision checks are discrete; planning scene snapshot is not an online guard.
* On a failed stage, stop and inspect Gazebo/MoveIt before restarting the task.
  Do not repeatedly replay saved trajectories from changed robot poses.
* This is NOT suitable for a physical UR5 or safety-critical operation.
* The new supervisor requires the earlier TF remapping in
  collaborative_robot_cell_dynamic/launch_dynamic_scene.sh (tf_local,
  tf_static_local) and the configured KDL solver in dual_moveit.launch.py.
