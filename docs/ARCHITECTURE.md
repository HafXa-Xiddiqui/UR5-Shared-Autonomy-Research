# System architecture

```text
                           RESEARCH REPOSITORY
                                   |
                +------------------+------------------+
                |                  |                  |
         simulation/     MultiRobot_Collaboration/   hardware/
          UR5 mock       UR5 + UR7e Gazebo          REAL UR5
        domain 47       domain 47                    domain 0
        single arm      two-arm workspace           supervised only
                |                  |                  |
       RRT/Servo mock      Gazebo + controllers      UR driver + MoveIt
       obstacle demo       + MoveIt combined          + safety reviews
                                   |
                 individual pick/virtual grasp/lift
                                   |
                 candidate shared transfer trajectories
                                   |
                      offline conflict checker
                                   |
                 local prefix + RRTConnect suffix repair
                                   |
                      joint trajectory validation
                                   |
                       coordinated Gazebo execution
```

The directories are separate entry points, **not** three phases of a single executable. The real-UR5 `hardware/` folder is not part of the two-robot simulation.

Important file relationships:

- `MultiRobot_Collaboration/start_multi_robot_sim_v2.py`: orchestration and readiness of Gazebo, ROS bridges/controllers and MoveIt.
- `MultiRobot_Collaboration/collaborative_robot_cell_dynamic/`: controlled robot world generation.
- `MultiRobot_Collaboration/multi_robot_shared_autonomy/config/`: combined URDF/SRDF descriptions.
- `.../launch/dual_moveit.launch.py`: combined planning server.
- `.../scripts/dual_robot_shared_pick_place.py`: generic task execution and object handling.
- `.../scripts/dual_conflict_local_repair_demo.py`: conflict benchmark and local repair behavior.
- `.../scripts/coordination_utils.py`: common timing/coordination helpers, including the v2.1 smoothing update.

For the exact call flow, inspect source code; names in a diagram should not be treated as executable APIs.
