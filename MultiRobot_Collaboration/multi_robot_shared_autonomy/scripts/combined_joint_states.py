#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class CombinedJointStates(Node):

    def __init__(self):
        super().__init__(
            "combined_joint_states",
            parameter_overrides=[]
        )

        self.latest = {}
        self.received_at = {}

        for robot in ("ur5", "ur7e"):
            self.create_subscription(
                JointState,
                f"/{robot}/joint_states",
                lambda msg, r=robot: self.callback(r, msg),
                10
            )

        self.publisher = self.create_publisher(
            JointState,
            "/joint_states",
            10
        )

        self.timer = self.create_timer(
            0.05,
            self.publish_combined
        )

        self.get_logger().info(
            "Waiting for UR5 and UR7e joint states"
        )

    def callback(self, robot, msg):
        expected = {
            f"{robot}_{joint}"
            for joint in (
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint"
            )
        }

        if not expected.issubset(set(msg.name)):
            return

        self.latest[robot] = msg
        self.received_at[robot] = time.monotonic()

    def publish_combined(self):
        if len(self.latest) != 2:
            return

        now = time.monotonic()

        if any(
            now - self.received_at[r] > 1.0
            for r in ("ur5", "ur7e")
        ):
            return

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()

        for robot in ("ur5", "ur7e"):
            state = self.latest[robot]

            msg.name.extend(state.name)
            msg.position.extend(state.position)

            if len(state.velocity) == len(state.name):
                msg.velocity.extend(state.velocity)
            else:
                msg.velocity.extend(
                    [0.0] * len(state.name)
                )

        self.publisher.publish(msg)


def main():
    rclpy.init()

    node = CombinedJointStates()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
