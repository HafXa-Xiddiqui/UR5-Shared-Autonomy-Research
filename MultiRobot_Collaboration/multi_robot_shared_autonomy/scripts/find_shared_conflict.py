#!/usr/bin/env python3

import json
import random
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity


ROOT = Path(__file__).resolve().parents[1]
ROBOTS = ("ur5", "ur7e")

JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


class ConflictSearch(Node):

    def __init__(self):
        super().__init__("shared_conflict_search")

        self.current = None

        self.create_subscription(
            JointState,
            "/joint_states",
            self.on_state,
            10,
        )

        self.client = self.create_client(
            GetStateValidity,
            "/check_state_validity",
        )

    def on_state(self, msg):
        expected = {
            f"{r}_{j}"
            for r in ROBOTS
            for j in JOINTS
        }

        if (
            expected.issubset(set(msg.name))
            and len(msg.name) == len(msg.position)
        ):
            self.current = dict(zip(msg.name, msg.position))

    def check(self, state):

        req = GetStateValidity.Request()
        req.group_name = "both_arms"

        req.robot_state = RobotState()
        req.robot_state.joint_state = JointState()
        req.robot_state.joint_state.name = list(state.keys())
        req.robot_state.joint_state.position = list(state.values())

        future = self.client.call_async(req)

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=5.0,
        )

        if not future.done() or future.result() is None:
            raise RuntimeError("MoveIt collision check failed")

        return future.result()

    def sample(self, robot, rng):

        # Candidate configurations only.
        # Joint bounds and collision validity are checked
        # by MoveIt before a candidate is accepted.

        values = [
            rng.uniform(-1.4, 1.4),
            rng.uniform(-2.2, -0.45),
            rng.uniform(0.5, 2.4),
            rng.uniform(-2.1, -0.9),
            rng.uniform(-2.0, -1.0),
            0.0,
        ]

        return {
            f"{robot}_{joint}": value
            for joint, value in zip(JOINTS, values)
        }

    def run(self):

        if not self.client.wait_for_service(timeout_sec=10):
            raise RuntimeError("MoveIt collision service unavailable")

        deadline = time.monotonic() + 10

        while self.current is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        if self.current is None:
            raise RuntimeError("Combined joint states unavailable")

        start = dict(self.current)

        if not self.check(start).valid:
            raise RuntimeError("Current configuration is invalid")

        rng = random.Random(2026)

        print("\nSEARCHING FOR SHARED-WORKSPACE CONFLICT")
        print("Maximum candidate pairs: 500")
        print("Robot motion: DISABLED\n")

        for attempt in range(1, 501):

            q5 = self.sample("ur5", rng)
            q7 = self.sample("ur7e", rng)

            combined = dict(start)
            combined.update(q5)
            combined.update(q7)

            response = self.check(combined)

            if response.valid:
                continue

            # Identify invalid pairs that are individually valid.
            only_ur5 = dict(start)
            only_ur5.update(q5)

            only_ur7e = dict(start)
            only_ur7e.update(q7)

            valid5 = self.check(only_ur5).valid
            valid7 = self.check(only_ur7e).valid

            if valid5 and valid7:

                contacts = [
                    [c.contact_body_1, c.contact_body_2]
                    for c in response.contacts
                ]

                result = {
                    "experiment": "shared_workspace_conflict",
                    "attempt": attempt,
                    "start": start,
                    "ur5_goal": q5,
                    "ur7e_goal": q7,
                    "ur5_individually_valid": True,
                    "ur7e_individually_valid": True,
                    "combined_valid": False,
                    "contacts": contacts,
                }

                output = ROOT / "results" / "conflict_candidate.json"
                output.parent.mkdir(exist_ok=True)

                output.write_text(json.dumps(result, indent=2))

                print("\n===== CONFLICT FOUND =====")
                print("Attempt:", attempt)
                print("UR5 individually valid: YES")
                print("UR7e individually valid: YES")
                print("Combined configuration valid: NO")

                for pair in contacts[:10]:
                    print("Contact:", pair)

                print("\nSaved:", output)
                print("No robot motion commanded.")
                return

            if attempt % 50 == 0:
                print(f"Checked {attempt} candidate pairs...")

        print("\n===== SEARCH FINISHED =====")
        print("No qualifying conflict found in 500 attempts.")
        print("This does not prove that conflicts are impossible.")
        print("We may need different targets or cell geometry.")


def main():

    rclpy.init()
    node = ConflictSearch()

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
