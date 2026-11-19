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
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from action_msgs.msg import GoalStatus


ROOT = Path(__file__).resolve().parents[1]
ROBOTS = ("ur5", "ur7e")
SCALE = 4.0


class DualRRTExecutor(Node):

    def __init__(self):
        super().__init__("dual_rrt_executor")

        self.positions = {}
        self.action_clients = {}

        self.create_subscription(
            JointState,
            "/joint_states",
            self.on_state,
            10,
        )

        for robot in ROBOTS:
            self.action_clients[robot] = ActionClient(
                self,
                FollowJointTrajectory,
                f"/{robot}/joint_trajectory_controller/follow_joint_trajectory",
            )

    def on_state(self, msg):
        if len(msg.name) == 12 and len(msg.position) == 12:
            if len(set(msg.name)) == 12:
                self.positions = dict(zip(msg.name, msg.position))

    def spin_until(self, condition, timeout):
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            if condition():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)

        return condition()

    def load(self, robot):
        path = ROOT / "results" / f"{robot}_rrt_first_plan.json"
        plan = json.loads(path.read_text())

        names = plan["joint_names"]
        points = plan["waypoints"]

        expected = {
            f"{robot}_{joint}"
            for joint in (
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint",
            )
        }

        if set(names) != expected or len(names) != 6:
            raise RuntimeError(f"{robot}: invalid joint names")

        if len(points) < 2:
            raise RuntimeError(f"{robot}: insufficient waypoints")

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names

        previous = -1.0

        for waypoint in points:
            t = float(waypoint["time"]) * SCALE
            q = [float(x) for x in waypoint["positions"]]

            if (
                not math.isfinite(t)
                or t <= previous
                or len(q) != 6
                or not all(math.isfinite(x) for x in q)
            ):
                raise RuntimeError(f"{robot}: invalid trajectory")

            previous = t

            p = JointTrajectoryPoint()
            p.positions = q

            nanoseconds = round(t * 1e9)
            p.time_from_start.sec = nanoseconds // 1000000000
            p.time_from_start.nanosec = nanoseconds % 1000000000

            goal.trajectory.points.append(p)

        return plan, goal

    def run(self, execute):

        if not self.spin_until(
            lambda: len(self.positions) == 12, 10
        ):
            raise RuntimeError("Combined joint feedback unavailable")

        plans = {}
        goals = {}

        for robot in ROBOTS:
            plans[robot], goals[robot] = self.load(robot)

        print("\n===== START-STATE VERIFICATION =====")

        for robot in ROBOTS:
            plan = plans[robot]

            current = [
                self.positions[name]
                for name in plan["joint_names"]
            ]

            error = max(
                abs(a - b)
                for a, b in zip(current, plan["start"])
            )

            print(f"{robot}: maximum start error = {error:.6f} rad")

            if error > 0.02:
                raise RuntimeError(
                    f"{robot}: current state differs from planned start"
                )

        for robot in ROBOTS:
            if not self.action_clients[robot].wait_for_server(
                timeout_sec=5
            ):
                raise RuntimeError(
                    f"{robot}: trajectory action unavailable"
                )

        report_path = ROOT / "results" / "shared_conflict_report.json"

        if not report_path.exists():
            raise RuntimeError("Shared collision report missing")

        report = json.loads(report_path.read_text())

        if report.get("conflicts"):
            raise RuntimeError("Shared collision report contains conflicts")

        if report.get("sampling_interval", 1.0) > 0.02:
            raise RuntimeError("Collision sampling is too coarse")

        # Ensure report was generated after both plan files.
        report_time = report_path.stat().st_mtime

        for robot in ROBOTS:
            plan_path = ROOT / "results" / f"{robot}_rrt_first_plan.json"
            if report_time < plan_path.stat().st_mtime:
                raise RuntimeError("Collision report is outdated")

        print("Both action servers available")
        print("Both starting configurations match")
        print("Shared sampled collision check passed")

        for robot in ROBOTS:
            duration = goals[robot].trajectory.points[-1].time_from_start
            seconds = duration.sec + duration.nanosec * 1e-9
            print(f"{robot}: {seconds:.2f} s trajectory")

        if not execute:
            print("\nDUAL RRT PREFLIGHT PASSED")
            print("No movement commanded.")
            return

        print("\nSending both trajectory goals...")

        send_futures = {
            robot: self.action_clients[robot].send_goal_async(goals[robot])
            for robot in ROBOTS
        }

        if not self.spin_until(
            lambda: all(f.done() for f in send_futures.values()), 10
        ):
            raise RuntimeError("Goal acceptance timeout; inspect both robots")

        handles = {
            robot: future.result()
            for robot, future in send_futures.items()
        }

        if not all(h is not None and h.accepted for h in handles.values()):
            for h in handles.values():
                if h is not None and h.accepted:
                    h.cancel_goal_async()
            raise RuntimeError("One or more trajectory goals rejected")

        print("Both goals accepted")

        result_futures = {
            robot: handles[robot].get_result_async()
            for robot in ROBOTS
        }

        if not self.spin_until(
            lambda: all(f.done() for f in result_futures.values()), 40
        ):
            for h in handles.values():
                h.cancel_goal_async()
            raise RuntimeError("Execution timeout; inspect both controllers")

        all_ok = True

        for robot in ROBOTS:
            result = result_futures[robot].result()

            success = (
                result.status == GoalStatus.STATUS_SUCCEEDED
                and result.result.error_code == 0
            )

            print(f"{robot}: {'SUCCESS' if success else 'FAILED'}")
            all_ok = all_ok and success

        if not all_ok:
            raise RuntimeError("Dual trajectory execution failed")

        # Refresh feedback after both results.
        self.spin_until(lambda: False, 0.3)

        for robot in ROBOTS:
            plan = plans[robot]
            names = plan["joint_names"]
            target = goals[robot].trajectory.points[-1].positions

            error = max(
                abs(self.positions[name] - q)
                for name, q in zip(names, target)
            )

            print(f"{robot}: final position error = {error:.6f} rad")

            if error > 0.02:
                raise RuntimeError(
                    f"{robot}: final joint feedback outside tolerance"
                )

        print("\nDUAL FULL-ARM EXECUTION PASSED")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    node = DualRRTExecutor()

    try:
        node.run(args.execute)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
