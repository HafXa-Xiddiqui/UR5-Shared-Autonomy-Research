#!/usr/bin/env python3

import time
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
from action_msgs.msg import GoalStatus


JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

HOME = [0.0, -1.5707963, 1.5707963,
        -1.5707963, -1.5707963, 0.0]


class DualRobotCoordinator(Node):

    def __init__(self):
        super().__init__("dual_robot_coordinator")

        self.robots = ["ur5", "ur7e"]
        self.states = {}

        self.action_clients = {}

        for robot in self.robots:

            self.create_subscription(
                JointState,
                f"/{robot}/joint_states",
                lambda msg, r=robot: self.state_callback(r, msg),
                10,
            )

            self.action_clients[robot] = ActionClient(
                self,
                FollowJointTrajectory,
                f"/{robot}/joint_trajectory_controller/follow_joint_trajectory",
            )

        self.get_logger().info(
            "Dual-robot coordinator initialized"
        )

    def state_callback(self, robot, msg):
        self.states[robot] = dict(
            zip(msg.name, msg.position)
        )

    def wait_for_states(self):

        deadline = time.monotonic() + 10.0

        while time.monotonic() < deadline:

            rclpy.spin_once(self, timeout_sec=0.1)

            if len(self.states) == 2:
                return

        raise RuntimeError("Missing joint states")

    def prepare_trajectory(self, robot):

        names = [f"{robot}_{joint}" for joint in JOINTS]

        current = [
            self.states[robot][name]
            for name in names
        ]

        # Only proceed from the expected test configuration.
        for i in range(5):
            if abs(current[i] - HOME[i]) > 0.03:
                raise RuntimeError(
                    f"{robot}: unexpected arm position"
                )

        if abs(current[5]) > 0.6:
            raise RuntimeError(
                f"{robot}: wrist outside test range"
            )

        # Small relative movement of the final wrist.
        target = current.copy()

        if current[5] >= 0.1:
            target[5] -= 0.2
        else:
            target[5] += 0.2

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = names

        point = JointTrajectoryPoint()
        point.positions = target
        point.time_from_start.sec = 5

        goal.trajectory.points = [point]

        self.get_logger().info(
            f"{robot}: wrist {current[5]:.3f} -> {target[5]:.3f}"
        )

        return goal

    def run(self):

        self.wait_for_states()

        goals = {}

        for robot in self.robots:
            goals[robot] = self.prepare_trajectory(robot)

        for robot in self.robots:

            if not self.action_clients[robot].wait_for_server(
                timeout_sec=5.0
            ):
                raise RuntimeError(
                    f"{robot}: action server unavailable"
                )

        self.get_logger().info(
            "Both robots ready. Sending coordinated goals."
        )

        # Dispatch both without waiting for the first to finish.
        futures = {
            robot: self.action_clients[robot].send_goal_async(goals[robot])
            for robot in self.robots
        }

        deadline = time.monotonic() + 15.0

        while (
            not all(f.done() for f in futures.values())
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(self, timeout_sec=0.05)

        if not all(f.done() for f in futures.values()):
            raise RuntimeError("Goal acceptance timeout")

        results = {}

        for robot, future in futures.items():

            handle = future.result()

            if handle is None or not handle.accepted:
                raise RuntimeError(
                    f"{robot}: trajectory rejected"
                )

            results[robot] = handle.get_result_async()

        self.get_logger().info(
            "Both trajectories accepted."
        )

        deadline = time.monotonic() + 15.0

        while (
            not all(f.done() for f in results.values())
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(self, timeout_sec=0.05)

        if not all(f.done() for f in results.values()):
            raise RuntimeError(
                "Trajectory result timeout; inspect controllers"
            )

        success = True

        for robot, future in results.items():

            result = future.result()

            ok = (
                result.status == GoalStatus.STATUS_SUCCEEDED
                and result.result.error_code == 0
            )

            self.get_logger().info(
                f"{robot}: {'SUCCESS' if ok else 'FAILED'}"
            )

            success = success and ok

        if not success:
            raise RuntimeError(
                "One or more trajectories failed"
            )

        self.get_logger().info(
            "DUAL ROBOT TEST PASSED"
        )


def main():

    rclpy.init()

    node = DualRobotCoordinator()

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
