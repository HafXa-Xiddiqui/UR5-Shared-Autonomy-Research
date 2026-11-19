#!/usr/bin/env python3

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import RobotState, PlanningSceneComponents
from moveit_msgs.srv import GetStateValidity, GetPlanningScene
from action_msgs.msg import GoalStatus


ROOT = Path(__file__).resolve().parents[1]
JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


class RRTExecutor(Node):
    def __init__(self, robot):
        super().__init__("rrt_execution_test")
        self.robot = robot
        self.states = {}

        self.create_subscription(
            JointState, "/joint_states", self.on_state, 10
        )

        self.validator = self.create_client(
            GetStateValidity, "/check_state_validity"
        )

        self.scene_client = self.create_client(
            GetPlanningScene, "/get_planning_scene"
        )

        self.action = ActionClient(
            self,
            FollowJointTrajectory,
            f"/{robot}/joint_trajectory_controller/follow_joint_trajectory"
        )

    def on_state(self, msg):
        if len(msg.name) == 12 and len(msg.position) == 12:
            self.states = dict(zip(msg.name, msg.position))

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=10.0
        )
        if not future.done() or future.result() is None:
            raise RuntimeError("MoveIt service failed")
        return future.result()

    def run(self, execute):
        path = ROOT / "results" / f"{self.robot}_rrt_first_plan.json"
        plan = json.loads(path.read_text())

        names = plan["joint_names"]
        points = plan["waypoints"]

        expected = {f"{self.robot}_{joint}" for joint in JOINTS}
        if set(names) != expected or len(names) != 6:
            raise RuntimeError("Unexpected trajectory joints")

        if not points:
            raise RuntimeError("Empty trajectory")

        deadline = time.monotonic() + 10
        while len(self.states) != 12 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        if len(self.states) != 12:
            raise RuntimeError("Combined joint states unavailable")

        if not self.validator.wait_for_service(timeout_sec=5):
            raise RuntimeError("Collision checker unavailable")

        if not self.scene_client.wait_for_service(timeout_sec=5):
            raise RuntimeError("Planning scene unavailable")

        scene_request = GetPlanningScene.Request()
        scene_request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        )

        scene = self.call(self.scene_client, scene_request)
        objects = scene.scene.world.collision_objects

        if len(objects) < 14:
            raise RuntimeError(
                f"Expected at least 14 environment objects; found {len(objects)}"
            )

        current = [self.states[name] for name in names]
        start = [float(x) for x in plan["start"]]

        error = max(abs(a - b) for a, b in zip(current, start))
        print(f"Start-state maximum error: {error:.6f} rad")

        if error > 0.02:
            raise RuntimeError(
                "Robot is not at the saved trajectory start position"
            )

        # Validate every saved waypoint with the other robot stationary.
        for i, point in enumerate(points):
            positions = point["positions"]

            if len(positions) != 6:
                raise RuntimeError("Incorrect waypoint dimensions")

            combined = dict(self.states)
            combined.update(dict(zip(names, positions)))

            request = GetStateValidity.Request()
            request.group_name = "both_arms"
            request.robot_state = RobotState()
            request.robot_state.joint_state = JointState()
            request.robot_state.joint_state.name = list(combined)
            request.robot_state.joint_state.position = list(combined.values())

            response = self.call(self.validator, request)

            if not response.valid:
                raise RuntimeError(
                    f"Waypoint {i} failed collision validation"
                )

        print(f"PASS: {len(points)} saved waypoints validated")
        print(f"Environment objects: {len(objects)}")

        # Slower execution makes shoulder/elbow movement easier to see.
        scale = 4.0

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names

        last_time = -1.0

        for point in points:
            t = float(point["time"]) * scale

            if not math.isfinite(t) or t <= last_time:
                raise RuntimeError("Invalid waypoint timing")

            last_time = t

            p = JointTrajectoryPoint()
            p.positions = [float(x) for x in point["positions"]]
            p.time_from_start.sec = int(t)
            p.time_from_start.nanosec = round((t - int(t)) * 1e9)

            if p.time_from_start.nanosec == 1000000000:
                p.time_from_start.sec += 1
                p.time_from_start.nanosec = 0

            goal.trajectory.points.append(p)

        print(f"Robot: {self.robot}")
        print(f"Duration: {last_time:.2f} seconds")
        print("Trajectory validation: sampled waypoints only")

        if not execute:
            print("DRY RUN PASSED — No movement commanded")
            return

        if not self.action.wait_for_server(timeout_sec=5):
            raise RuntimeError("Trajectory action server unavailable")

        print("Sending saved RRTConnect trajectory...")

        future = self.action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10)

        if not future.done() or future.result() is None:
            raise RuntimeError("Goal acceptance timed out")

        handle = future.result()

        if not handle.accepted:
            raise RuntimeError("Controller rejected trajectory")

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=last_time + 15
        )

        if not result_future.done() or result_future.result() is None:
            raise RuntimeError(
                "Execution result timeout; inspect controller immediately"
            )

        result = result_future.result()
        success = (
            result.status == GoalStatus.STATUS_SUCCEEDED
            and result.result.error_code == 0
        )

        print("Execution:", "SUCCESS" if success else "FAILED")

        if not success:
            raise RuntimeError("Trajectory execution failed")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", choices=["ur5", "ur7e"], required=True)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    node = RRTExecutor(args.robot)

    try:
        node.run(args.execute)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
