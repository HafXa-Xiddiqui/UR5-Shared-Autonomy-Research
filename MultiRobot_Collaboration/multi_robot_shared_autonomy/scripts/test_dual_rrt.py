#!/usr/bin/env python3

import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetMotionPlan, GetStateValidity
from moveit_msgs.msg import Constraints, JointConstraint


JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


class DualRRTTest(Node):

    def __init__(self):
        super().__init__("dual_rrt_test")

        self.state = None

        self.create_subscription(
            JointState,
            "/joint_states",
            self.state_callback,
            10,
        )

        self.planner = self.create_client(
            GetMotionPlan,
            "/plan_kinematic_path",
        )

        self.validator = self.create_client(
            GetStateValidity,
            "/check_state_validity",
        )

    def state_callback(self, msg):
        expected = {
            f"{robot}_{joint}"
            for robot in ("ur5", "ur7e")
            for joint in JOINTS
        }

        if (
            expected.issubset(set(msg.name))
            and len(msg.position) == len(msg.name)
        ):
            self.state = msg

    def wait_for_state(self):
        deadline = time.monotonic() + 10.0

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

            if self.state is not None:
                return

        raise RuntimeError("Combined joint states unavailable")

    def call(self, client, request):
        future = client.call_async(request)

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=20.0,
        )

        if not future.done():
            raise RuntimeError("Service timeout")

        result = future.result()

        if result is None:
            raise RuntimeError("Service call failed")

        return result

    def plan(self, robot):

        names = [
            f"{robot}_{joint}"
            for joint in JOINTS
        ]

        positions = dict(
            zip(self.state.name, self.state.position)
        )

        start = [positions[name] for name in names]

        # Small shoulder-and-elbow test.
        # No trajectory execution in this script.
        target = start.copy()
        target[1] -= 0.20
        target[2] += 0.20

        print(f"\n========== {robot.upper()} ==========")
        print("Start:", [round(x, 4) for x in start])
        print("Goal: ", [round(x, 4) for x in target])

        request = GetMotionPlan.Request()
        motion = request.motion_plan_request

        motion.group_name = f"{robot}_arm"
        motion.pipeline_id = "ompl"
        motion.planner_id = "RRTConnectkConfigDefault"

        motion.allowed_planning_time = 5.0
        motion.num_planning_attempts = 3

        motion.max_velocity_scaling_factor = 0.1
        motion.max_acceleration_scaling_factor = 0.1

        motion.start_state = RobotState()
        motion.start_state.joint_state = self.state
        motion.start_state.is_diff = False

        goal = Constraints()

        for name, value in zip(names, target):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = value
            constraint.tolerance_above = 0.005
            constraint.tolerance_below = 0.005
            constraint.weight = 1.0

            goal.joint_constraints.append(constraint)

        motion.goal_constraints.append(goal)

        response = self.call(
            self.planner,
            request,
        ).motion_plan_response

        print("MoveIt error code:", response.error_code.val)

        if response.error_code.val != 1:
            print("RRTConnect could not find a valid plan.")
            return False

        trajectory = response.trajectory.joint_trajectory

        print("Planner:", motion.planner_id)
        print("Planning time:", response.planning_time)
        print("Trajectory waypoints:", len(trajectory.points))

        if not trajectory.points:
            print("ERROR: Empty trajectory")
            return False

        output = {
            "robot": robot,
            "group": motion.group_name,
            "planner": motion.planner_id,
            "joint_names": list(trajectory.joint_names),
            "start": start,
            "goal": target,
            "planning_time": response.planning_time,
            "waypoints": [
                {
                    "time": (
                        point.time_from_start.sec
                        + point.time_from_start.nanosec * 1e-9
                    ),
                    "positions": list(point.positions),
                }
                for point in trajectory.points
            ],
        }

        path = Path(__file__).resolve().parents[1]
        path = path / "results"
        path.mkdir(exist_ok=True)

        filename = path / f"{robot}_rrt_first_plan.json"

        filename.write_text(
            json.dumps(output, indent=2)
        )

        print("Saved:", filename)

        return True

    def run(self):

        self.wait_for_state()

        if not self.planner.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("MoveIt planning service unavailable")

        if not self.validator.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("Collision service unavailable")

        check = GetStateValidity.Request()
        check.group_name = "both_arms"
        check.robot_state.joint_state = self.state
        check.robot_state.is_diff = False

        result = self.call(self.validator, check)

        if not result.valid:
            raise RuntimeError(
                "Current robot configuration is invalid. "
                "Planning aborted."
            )

        print("Combined robot start state: VALID")

        results = {
            robot: self.plan(robot)
            for robot in ("ur5", "ur7e")
        }

        print("\n========== SUMMARY ==========")

        for robot, success in results.items():
            print(
                f"{robot}: "
                f"{'PLAN GENERATED' if success else 'PLANNING FAILED'}"
            )

        print("\nPlanning only. No robots were commanded.")


def main():
    rclpy.init()
    node = DualRRTTest()

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
