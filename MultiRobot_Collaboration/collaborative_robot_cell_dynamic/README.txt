Copy the scripts/ file and launch_dynamic_scene.sh to:
.../MultiRobot_Collaboration/collaborative_robot_cell_dynamic/
This uses your already-generated controlled URDFs, YAML files and original table world.
Close previous Gazebo instances, run ./launch_dynamic_scene.sh --build-only,
then ./launch_dynamic_scene.sh. Check Gazebo diagnostics + controller managers.
Warning: Gazebo's 'gz sdf -k' may reject ros2_control extension joint
entries as duplicates; this builder checks actual physical joint names separately.
No simulation/controller startup tests have been run in your environment.
