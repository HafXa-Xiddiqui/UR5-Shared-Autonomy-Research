#!/usr/bin/env python3

import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState, Constraints, JointConstraint
from moveit_msgs.srv import GetMotionPlan, GetStateValidity


ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"

ROBOTS = ("ur5", "ur7e")
JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


class ConflictPlanner(Node):

    def __init__(self):
        super().__init__("conflicting_trajectory_planner")

        self.current = None

        self.create_subscription(
            JointState,
            "/joint_states",
            self.on_state,
            10,
        )

        self.plan_client = self.create_client(
            GetMotionPlan,
            "/plan_kinematic_path",
        )

        self.valid_client = self.create_client(
            GetStateValidity,
            "/check_state_validity",
        )

    def on_state(self, msg):
        expected = {
            f"{robot}_{joint}"
            for robot in ROBOTS
            for joint in JOINTS
        }

        if (
            len(msg.name) == len(msg.position)
            and expected.issubset(set(msg.name))
        ):
            self.current = dict(zip(msg.name, msg.position))

    def call(self, client, request):
        future = client.call_async(request)

        rclpy.spin_until_future_complete(
            self, future, timeout_sec=30.0
        )

        if not future.done() or future.result() is None:
            raise RuntimeError("ROS service call failed or timed out")

        return future.result()

    def valid(self, positions):
        request = GetStateValidity.Request()
        request.group_name = "both_arms"

        state = RobotState()
        state.joint_state.name = list(positions)
        state.joint_state.position = list(positions.values())
        request.robot_state = state

        return self.call(self.valid_client, request)

    def plan(self, robot, start, goal):

        request = GetMotionPlan.Request()
        motion = request.motion_plan_request

        motion.group_name = f"{robot}_arm"
        motion.planner_id = "RRTConnectkConfigDefault"

        motion.allowed_planning_time = 10.0
        motion.num_planning_attempts = 3

        motion.max_velocity_scaling_factor = 0.1
        motion.max_acceleration_scaling_factor = 0.1

        motion.start_state = RobotState()
        motion.start_state.joint_state.name = list(start)
        motion.start_state.joint_state.position = list(start.values())

        constraints = Constraints()

        for joint, target in goal.items():
            jc = JointConstraint()
            jc.joint_name = joint
            jc.position = float(target)
            jc.tolerance_above = 0.001
            jc.tolerance_below = 0.001
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        motion.goal_constraints = [constraints]

        response = self.call(
            self.plan_client, request
        ).motion_plan_response

        if response.error_code.val != 1:
            print(
                f"{robot}: PLANNING FAILED "
                f"(MoveIt code {response.error_code.val})"
            )
            return None

        trajectory = response.trajectory.joint_trajectory

        if not trajectory.points:
            raise RuntimeError(f"{robot}: empty trajectory")

        names = list(trajectory.joint_names)

        if set(names) != set(goal):
            raise RuntimeError(f"{robot}: unexpected trajectory joints")

        points = []

        for point in trajectory.points:
            t = (
                point.time_from_start.sec
                + point.time_from_start.nanosec * 1e-9
            )

            points.append({
                "time": t,
                "positions": list(point.positions),
            })

        result = {
            "robot": robot,
            "planner": "RRTConnectkConfigDefault",
            "joint_names": names,
            "start": [start[n] for n in names],
            "goal": [goal[n] for n in names],
            "duration": points[-1]["time"],
            "planning_time": response.planning_time,
            "waypoints": points,
        }

        output = RESULTS / f"{robot}_conflict_plan.json"
        output.write_text(json.dumps(result, indent=2))

        print(f"\n{robot.upper()}")
        print("Planning: SUCCESS")
        print("Waypoints:", len(points))
        print("Duration:", round(result["duration"], 3), "s")
        print("Saved:", output)

        return result

    @staticmethod
    def interpolate(plan, t):

        points = plan["waypoints"]

        if t <= points[0]["time"]:
            values = points[0]["positions"]

        elif t >= points[-1]["time"]:
            values = points[-1]["positions"]

        else:
            values = None

            for a, b in zip(points[:-1], points[1:]):
                if a["time"] <= t <= b["time"]:

                    dt = b["time"] - a["time"]

                    alpha = (
                        (t - a["time"]) / dt
                        if dt > 0 else 0.0
                    )

                    values = [
                        x + alpha * (y - x)
                        for x, y in zip(
                            a["positions"],
                            b["positions"],
                        )
                    ]
                    break

            if values is None:
                raise RuntimeError("Interpolation failed")

        return dict(zip(plan["joint_names"], values))

    def run(self):

        if not self.plan_client.wait_for_service(timeout_sec=10):
            raise RuntimeError("MoveIt planning service unavailable")

        if not self.valid_client.wait_for_service(timeout_sec=10):
            raise RuntimeError("MoveIt collision service unavailable")

        deadline = time.monotonic() + 10

        while self.current is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        if self.current is None:
            raise RuntimeError("12-joint feedback unavailable")

        candidate = json.loads(
            (RESULTS / "conflict_candidate.json").read_text()
        )

        start = dict(self.current)

        # The saved candidate must belong to the current scene.
        saved_start = candidate["start"]

        max_error = max(
            abs(start[name] - saved_start[name])
            for name in saved_start
        )

        print("Saved/current start error:", round(max_error, 6))

        if max_error > 0.03:
            raise RuntimeError(
                "Robot positions changed since conflict search. "
                "Generate a new conflict candidate."
            )

        goals = {
            "ur5": candidate["ur5_goal"],
            "ur7e": candidate["ur7e_goal"],
        }

        if not self.valid(start).valid:
            raise RuntimeError("Current start configuration invalid")

        print("\n===== VERIFY CONFLICT CANDIDATE =====")

        for robot in ROBOTS:
            individual = dict(start)
            individual.update(goals[robot])

            if not self.valid(individual).valid:
                raise RuntimeError(
                    f"{robot}: goal is no longer individually valid"
                )

            print(f"{robot}: individual goal VALID")

        combined = dict(start)

        for robot in ROBOTS:
            combined.update(goals[robot])

        combined_result = self.valid(combined)

        if combined_result.valid:
            raise RuntimeError(
                "Saved target conflict no longer exists"
            )

        print("Combined target: COLLISION DETECTED")

        print("\n===== INDEPENDENT RRTCONNECT PLANNING =====")

        plans = {}

        for robot in ROBOTS:
            plan = self.plan(robot, start, goals[robot])

            if plan is None:
                print(
                    "\nBenchmark incomplete: one robot has no "
                    "valid independent trajectory."
                )
                print("No motion commanded.")
                return

            plans[robot] = plan

        print("\n===== SIMULTANEOUS TRAJECTORY CHECK =====")

        duration = max(
            plans[r]["duration"] for r in ROBOTS
        )

        dt = 0.05
        samples = math.ceil(duration / dt) + 1

        conflicts = []

        for i in range(samples):

            t = min(i * dt, duration)

            state = dict(start)

            for robot in ROBOTS:
                state.update(self.interpolate(plans[robot], t))

            response = self.valid(state)

            if not response.valid:
                conflicts.append(t)

        report = {
            "scenario": "independent_conflicting_targets",
            "planner": "RRTConnectkConfigDefault",
            "simulation_only": True,
            "execution_performed": False,
            "sampling_interval": dt,
            "samples_checked": samples,
            "invalid_samples": len(conflicts),
            "first_conflict_time": (
                conflicts[0] if conflicts else None
            ),
            "last_conflict_time": (
                conflicts[-1] if conflicts else None
            ),
            "combined_final_goal_valid": False,
        }

        output = RESULTS / "trajectory_conflict_report.json"
        output.write_text(json.dumps(report, indent=2))

        print("Samples checked:", samples)
        print("Invalid samples:", len(conflicts))

        if conflicts:
            print(
                "First detected conflict:",
                round(conflicts[0], 3), "s"
            )
            print(
                "Last detected conflict:",
                round(conflicts[-1], 3), "s"
            )
        else:
            print("No conflicts found in the sampled trajectory")

        print("Saved:", output)
        print("\nPLANNING-ONLY EXPERIMENT COMPLETE")
        print("No robot motion commanded.")


def main():
    rclpy.init()
    node = ConflictPlanner()

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
