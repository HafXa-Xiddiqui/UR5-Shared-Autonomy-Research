#!/usr/bin/env python3
"""Simulation-only UR5 grasp feasibility probe (no trajectory execution)."""
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import RobotState, Constraints, JointConstraint
from moveit_msgs.srv import GetPositionIK, GetMotionPlan, GetStateValidity
from tf2_ros import Buffer, TransformListener
from rclpy.duration import Duration

JOINTS = ('shoulder_pan_joint','shoulder_lift_joint','elbow_joint','wrist_1_joint','wrist_2_joint','wrist_3_joint')
ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / 'results'
BOX = (-0.35, -0.20, 0.775)

class Probe(Node):
    def __init__(self):
        super().__init__('ur5_grasp_probe')
        self.states = None
        self.create_subscription(JointState, '/joint_states', self.on_state, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.ik = self.create_client(GetPositionIK, '/compute_ik')
        self.plan = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.valid = self.create_client(GetStateValidity, '/check_state_validity')

    def on_state(self, msg):
        if len(msg.name) == len(msg.position):
            s = dict(zip(msg.name, msg.position))
            if all(f'ur5_{j}' in s for j in JOINTS) and all(f'ur7e_{j}' in s for j in JOINTS):
                self.states = s

    def call(self, client, req, timeout=20):
        f = client.call_async(req)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not f.done():
            rclpy.spin_once(self, timeout_sec=0.08)
        if not f.done() or f.result() is None:
            raise RuntimeError(f'Service call failed/time out: {client.srv_name}')
        return f.result()

    def robot_state(self, s):
        r = RobotState()
        r.joint_state.name = list(s)
        r.joint_state.position = list(s.values())
        return r

    def run(self):
        for c in (self.ik, self.plan, self.valid):
            if not c.wait_for_service(timeout_sec=8):
                raise RuntimeError(f'Missing MoveIt service: {c.srv_name}')
        deadline = time.monotonic() + 10
        while self.states is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.states is None:
            raise RuntimeError('Need a combined 12-joint /joint_states message')

        # Use live TF, not an assumed orientation from a previous run.
        tf = None
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            try:
                tf = self.tf_buffer.lookup_transform('world', 'ur5_gripper_palm', rclpy.time.Time())
                break
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.1)
        if tf is None:
            raise RuntimeError('No TF world -> ur5_gripper_palm; check state publisher and clock')

        cur = self.states.copy()
        print('Simulation-only; NO trajectory execution')
        print('Gripper current XYZ:', tuple(round(v, 3) for v in (tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z)))
        print('Box center:', BOX)
        print('Orientation: currently measured palm quaternion (first feasibility test)')
        print('NOTE: geometric approach targets are exploratory; no grasp clearance assumed.\n')

        # Palm positions ABOVE block. The actual grasp offset, palm geometry and orientation
        # still require verification before lowering or grasping.
        target_xyzs = [(-0.35, -0.20, 1.02), (-0.35, -0.20, 0.95)]
        for idx, xyz in enumerate(target_xyzs, 1):
            req = GetPositionIK.Request()
            ik = req.ik_request
            ik.group_name = 'ur5_arm'
            ik.ik_link_name = 'ur5_gripper_palm'
            ik.robot_state = self.robot_state(cur)
            ik.avoid_collisions = True
            ik.timeout.sec = 3
            # ROS 2 Jazzy: PositionIKRequest has no attempts field
            pose = PoseStamped()
            pose.header.frame_id = 'world'
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = xyz
            pose.pose.orientation = tf.transform.rotation
            ik.pose_stamped = pose
            print(f'Candidate {idx}: palm xyz={xyz}')
            res = self.call(self.ik, req, timeout=12)
            print('  IK error code:', res.error_code.val)
            if res.error_code.val != 1:
                continue
            solved = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
            goal = {f'ur5_{j}': solved[f'ur5_{j}'] for j in JOINTS}
            if not all(math.isfinite(v) for v in goal.values()):
                print('  IK returned nonfinite joint values; reject')
                continue
            # Build a complete combined start state; UR7e remains fixed during planning.
            valid_req = GetStateValidity.Request()
            valid_req.group_name = 'both_arms'
            combined = dict(cur)
            combined.update(goal)
            valid_req.robot_state = self.robot_state(combined)
            validity = self.call(self.valid, valid_req)
            print('  Combined target valid:', validity.valid)
            if not validity.valid:
                continue

            motion_req = GetMotionPlan.Request()
            m = motion_req.motion_plan_request
            m.group_name = 'ur5_arm'
            m.planner_id = 'RRTConnectkConfigDefault'
            m.allowed_planning_time = 10.0
            m.num_planning_attempts = 3
            m.max_velocity_scaling_factor = 0.1
            m.max_acceleration_scaling_factor = 0.1
            m.start_state = self.robot_state(cur)
            con = Constraints()
            for name, value in goal.items():
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = value
                jc.tolerance_above = 0.001
                jc.tolerance_below = 0.001
                jc.weight = 1.0
                con.joint_constraints.append(jc)
            m.goal_constraints = [con]
            plan_res = self.call(self.plan, motion_req, timeout=25).motion_plan_response
            print('  RRTConnect result:', plan_res.error_code.val)
            if plan_res.error_code.val != 1:
                continue
            traj = plan_res.trajectory.joint_trajectory
            if not traj.points:
                print('  Empty path; reject')
                continue
            # Recheck complete combined configurations at the planned waypoint positions.
            # This is still discrete checking and is NOT execution authorization.
            ok = True
            for pt in traj.points:
                st = dict(cur)
                st.update(zip(traj.joint_names, pt.positions))
                vreq = GetStateValidity.Request()
                vreq.group_name = 'both_arms'
                vreq.robot_state = self.robot_state(st)
                if not self.call(self.valid, vreq).valid:
                    ok = False
                    break
            print('  Saved-waypoint collision check:', 'PASS' if ok else 'FAIL')
            if not ok:
                continue
            RESULTS.mkdir(exist_ok=True)
            path = RESULTS / 'ur5_box1_approach_probe.json'
            data = {'task': 'box_1_approach_probe', 'not_for_execution': True, 'box_center_world': BOX,
                    'target_palm_xyz': xyz, 'joint_names': list(traj.joint_names),
                    'start': [cur[n] for n in traj.joint_names],
                    'goal': [goal[n] for n in traj.joint_names],
                    'waypoints': [{'time': p.time_from_start.sec+p.time_from_start.nanosec*1e-9,
                                   'positions': list(p.positions)} for p in traj.points]}
            path.write_text(json.dumps(data, indent=2))
            print('  PATH FOUND:', len(traj.points), 'waypoints')
            print('  Saved:', path)
            print('  PLANNING ONLY; do not execute or lower the palm yet.')
            return
        print('\nNo valid approach plan found using the current gripper orientation.')
        print('Next: test alternative approach orientations / reachability; do not force a move.')


def main():
    rclpy.init()
    node = Probe()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
