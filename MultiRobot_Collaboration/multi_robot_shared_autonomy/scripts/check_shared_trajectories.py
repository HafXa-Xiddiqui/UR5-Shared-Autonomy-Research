#!/usr/bin/env python3

import json
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity


RESULTS = Path(__file__).resolve().parents[1] / "results"
DT = 0.02


def load_plan(robot):
    path = RESULTS / f"{robot}_rrt_first_plan.json"
    data = json.loads(path.read_text())

    names = data["joint_names"]
    points = data["waypoints"]

    assert len(names) == 6
    assert points

    times = [float(p["time"]) for p in points]
    assert times == sorted(times)

    return data


def interpolate(plan, t):
    points = plan["waypoints"]

    if t <= points[0]["time"]:
        return points[0]["positions"]

    if t >= points[-1]["time"]:
        return points[-1]["positions"]

    for a, b in zip(points[:-1], points[1:]):
        if a["time"] <= t <= b["time"]:
            duration = b["time"] - a["time"]

            if duration <= 0:
                return b["positions"]

            alpha = (t - a["time"]) / duration

            return [
                x + alpha * (y - x)
                for x, y in zip(
                    a["positions"], b["positions"]
                )
            ]

    raise RuntimeError("Interpolation failed")


class SharedTrajectoryChecker(Node):

    def __init__(self):
        super().__init__("shared_trajectory_checker")

        self.client = self.create_client(
            GetStateValidity,
            "/check_state_validity"
        )

    def check(self, names, positions):
        request = GetStateValidity.Request()
        request.group_name = "both_arms"

        request.robot_state = RobotState()
        request.robot_state.joint_state = JointState()
        request.robot_state.joint_state.name = names
        request.robot_state.joint_state.position = positions
        request.robot_state.is_diff = False

        future = self.client.call_async(request)

        rclpy.spin_until_future_complete(
            self, future, timeout_sec=5.0
        )

        if not future.done() or future.result() is None:
            raise RuntimeError(
                "MoveIt collision-check service failed"
            )

        return future.result()

    def run(self):
        ur5 = load_plan("ur5")
        ur7e = load_plan("ur7e")

        names = ur5["joint_names"] + ur7e["joint_names"]

        if len(set(names)) != 12:
            raise RuntimeError("Duplicate joint names")

        if not self.client.wait_for_service(timeout_sec=10):
            raise RuntimeError(
                "MoveIt collision service unavailable"
            )

        duration = max(
            ur5["waypoints"][-1]["time"],
            ur7e["waypoints"][-1]["time"]
        )

        print("\nSHARED TRAJECTORY CHECK")
        print("UR5 duration:",
              ur5["waypoints"][-1]["time"])
        print("UR7e duration:",
              ur7e["waypoints"][-1]["time"])
        print("Sampling interval:", DT)

        import math

        steps = math.ceil(duration / DT)
        conflicts = []

        for i in range(steps + 1):
            t = min(i * DT, duration)

            q5 = interpolate(ur5, t)
            q7 = interpolate(ur7e, t)

            response = self.check(
                names,
                q5 + q7
            )

            if not response.valid:
                contacts = [
                    (
                        c.contact_body_1,
                        c.contact_body_2
                    )
                    for c in response.contacts
                ]

                conflicts.append({
                    "time": t,
                    "contacts": contacts
                })

        print("\n========== RESULTS ==========")
        print("Samples checked:", steps + 1)
        print("Invalid samples:", len(conflicts))

        if conflicts:
            print("First invalid time:",
                  conflicts[0]["time"])

            for pair in conflicts[0]["contacts"][:5]:
                print("Contact:", pair)

            print("RESULT: POTENTIAL CONFLICT")
        else:
            print(
                "RESULT: NO COLLISIONS AT SAMPLED STATES"
            )

        output = RESULTS / "shared_conflict_report.json"

        output.write_text(
            json.dumps({
                "duration": duration,
                "sampling_interval": DT,
                "conflicts": conflicts
            }, indent=2)
        )

        print("Saved:", output)
        print("No robot motion commanded.")


def main():
    rclpy.init()
    node = SharedTrajectoryChecker()

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
