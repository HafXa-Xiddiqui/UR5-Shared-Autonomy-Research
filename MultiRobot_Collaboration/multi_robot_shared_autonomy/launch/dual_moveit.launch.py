#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    root = Path(__file__).resolve().parents[1]
    config = root / "config"

    urdf = (config / "dual_robot.urdf").read_text()
    srdf = (config / "dual_robot.srdf").read_text()

    ompl = {
        "planning_plugins": [
            "ompl_interface/OMPLPlanner"
        ],

        "request_adapters": [
            "default_planning_request_adapters/ResolveConstraintFrames",
            "default_planning_request_adapters/ValidateWorkspaceBounds",
            "default_planning_request_adapters/CheckStartStateBounds",
            "default_planning_request_adapters/CheckStartStateCollision",
        ],

        "response_adapters": [
            "default_planning_response_adapters/AddTimeOptimalParameterization",
            "default_planning_response_adapters/ValidateSolution",
            "default_planning_response_adapters/DisplayMotionPath",
        ],

        "planner_configs": {
            "RRTConnectkConfigDefault": {
                "type": "geometric::RRTConnect",
                "range": 0.0,
            }
        },
    }

    # OMPL checks an edge every longest_valid_segment_fraction * (joint-space
    # extent).  Unset, OMPL uses 0.01; with +-2pi UR joints the extent of one
    # arm is 22*pi ~ 69 rad, i.e. one collision check per ~0.69 rad -- far too
    # coarse next to another arm and a 5 cm carried box.  RRTConnect then
    # returns paths that move_group's ValidateSolution rejects (FAILURE 99999)
    # or shortcuts are lost.  0.0005 -> ~0.035 rad per arm (both_arms has
    # twice the extent, so half the fraction gives the same spacing).
    resolution = {"ur5_arm": 0.0005, "ur7e_arm": 0.0005, "both_arms": 0.00025}
    for group in ("ur5_arm", "ur7e_arm", "both_arms"):
        ompl[group] = {
            "planner_configs": ["RRTConnectkConfigDefault"],
            "default_planner_config": "RRTConnectkConfigDefault",
            "enforce_joint_model_state_space": True,
            "longest_valid_segment_fraction": resolution[group],
        }

    parameters = {
        "robot_description": urdf,
        "robot_description_semantic": srdf,

        # KDL inverse kinematics for Cartesian grasp planning.
        "robot_description_kinematics": {
            group: {
                "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
                "kinematics_solver_search_resolution": 0.005,
                "kinematics_solver_timeout": 0.2,
            }
            for group in ("ur5_arm", "ur7e_arm")
        },

        # Acceleration limits for all 12 robot joints.
        "robot_description_planning": {
            "joint_limits": {
                f"{robot}_{joint}": {
                    "has_acceleration_limits": True,
                    "max_acceleration": 1.0,
                }
                for robot in ("ur5", "ur7e")
                for joint in (
                    "shoulder_pan_joint",
                    "shoulder_lift_joint",
                    "elbow_joint",
                    "wrist_1_joint",
                    "wrist_2_joint",
                    "wrist_3_joint",
                )
            }
        },

        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl,

        "use_sim_time": True,

        # Planning only: never execute automatically.
        "allow_trajectory_execution": False,

        "publish_robot_description": True,
        "publish_robot_description_semantic": True,

        "planning_scene_monitor": {
            "publish_planning_scene": True,
            "publish_geometry_updates": True,
            "publish_state_updates": True,
            "publish_transforms_updates": True,
        },
    }

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[parameters],
    )

    return LaunchDescription([move_group])
