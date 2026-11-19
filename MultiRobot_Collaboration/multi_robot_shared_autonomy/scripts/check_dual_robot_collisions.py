#!/usr/bin/env python3

import time
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity


class DualRobotCollisionChecker(Node):

    def __init__(self):
        super().__init__("dual_robot_collision_checker")

        self.latest_state = None

        self.create_subscription(
            JointState,
            "/joint_states",
            self.state_callback,
            10
        )

        self.client = self.create_client(
            GetStateValidity,
            "/check_state_validity"
        )

    def state_callback(self, msg):
        self.latest_state = msg

    def wait_for_joint_states(self):
        deadline = time.monotonic() + 10.0

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

            if self.latest_state is not None:
                names = self.latest_state.name

                if (
                    len(names) == 12
                    and len(set(names)) == 12
                    and len(self.latest_state.position) == 12
                    and sum(n.startswith("ur5_") for n in names) == 6
                    and sum(n.startswith("ur7e_") for n in names) == 6
                ):
                    return

        raise RuntimeError("Valid 12-joint state unavailable")

    def check_group(self, group):

        request = GetStateValidity.Request()

        request.group_name = group

        request.robot_state = RobotState()
        request.robot_state.joint_state = self.latest_state
        request.robot_state.is_diff = False

        future = self.client.call_async(request)

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=10.0
        )

        if not future.done():
            raise RuntimeError(
                f"{group}: collision service timeout"
            )

        response = future.result()

        if response is None:
            raise RuntimeError(
                f"{group}: collision service failed"
            )

        print(f"\n===== {group} =====")
        print("Valid:", response.valid)

        if response.contacts:
            print("Collision contacts:")

            for contact in response.contacts[:10]:
                print(
                    f"  {contact.contact_body_1} <-> "
                    f"{contact.contact_body_2}"
                )

        return response.valid

    def run(self):

        print("Waiting for combined joint states...")
        self.wait_for_joint_states()

        print("Waiting for MoveIt collision service...")

        if not self.client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(
                "/check_state_validity unavailable"
            )

        results = {}

        for group in (
            "ur5_arm",
            "ur7e_arm",
            "both_arms"
        ):
            results[group] = self.check_group(group)

        print("\n========== SUMMARY ==========")

        for group, valid in results.items():
            print(
                f"{group}: "
                f"{'PASS' if valid else 'COLLISION / INVALID'}"
            )


def main():
    rclpy.init()

    node = DualRobotCollisionChecker()

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
