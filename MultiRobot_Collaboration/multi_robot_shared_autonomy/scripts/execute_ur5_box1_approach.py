#!/usr/bin/env python3
"""Gazebo-only, guarded execution of the saved UR5 box_1 approach probe.

Dry run by default. This is *approach only*; no lowering, grasping or block movement.
Collision checking is sampled and the planning scene is a snapshot, not an online guard.
"""
import argparse
import json
import math
import os
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import RobotState, PlanningSceneComponents
from moveit_msgs.srv import GetStateValidity, GetPlanningScene
from tf2_ros import Buffer, TransformListener

RESULTS = Path(__file__).resolve().parents[1] / 'results'
PLAN_FILE = RESULTS / 'ur5_box1_approach_probe.json'
UR5 = [f'ur5_{j}' for j in ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                           'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')]
UR7 = [f'ur7e_{j}' for j in ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                             'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')]


def assert_simulation():
    if os.environ.get('ROS_DOMAIN_ID') != '47':
        raise RuntimeError('Expected isolated simulation ROS_DOMAIN_ID=47; refusing to proceed')
    try:
        services = subprocess.run(['gz', 'service', '-l'], capture_output=True,
                                  text=True, timeout=8, check=True).stdout
    except (OSError, subprocess.SubprocessError) as exc:
        raise RuntimeError(f'Cannot verify Gazebo world: {exc}') from exc
    if '/world/collaborative_pick_place/set_pose' not in services:
        raise RuntimeError('Gazebo collaborative_pick_place world not found')
    try:
        nodes = subprocess.run(['ros2', 'node', 'list'], capture_output=True,
                               text=True, timeout=8, check=True).stdout.splitlines()
    except (OSError, subprocess.SubprocessError) as exc:
        raise RuntimeError(f'Cannot inspect ROS controller managers: {exc}') from exc
    for name in ('/ur5/controller_manager', '/ur7e/controller_manager'):
        if nodes.count(name) != 1:
            raise RuntimeError(f'{name}: found {nodes.count(name)} instances, expected exactly 1')


class Approach(Node):
    def __init__(self):
        super().__init__('ur5_box1_approach_executor')
        self.positions = None
        self.last_state_time = 0.0
        self.create_subscription(JointState, '/joint_states', self.on_state, 10)
        self.valid = self.create_client(GetStateValidity, '/check_state_validity')
        self.scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.action_client = ActionClient(
            self, FollowJointTrajectory,
            '/ur5/joint_trajectory_controller/follow_joint_trajectory')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def on_state(self, msg):
        if len(msg.name) == len(msg.position) and len(set(msg.name)) == len(msg.name):
            state = dict(zip(msg.name, msg.position))
            if all(n in state and math.isfinite(state[n]) for n in UR5 + UR7):
                self.positions = state
                self.last_state_time = time.monotonic()

    def wait(self, condition, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.04)
            if condition():
                return True
        return condition()

    def request(self, client, req, timeout=6):
        future = client.call_async(req)
        if not self.wait(future.done, timeout) or future.result() is None:
            raise RuntimeError(f'Service failed or timed out: {client.srv_name}')
        return future.result()

    def load_plan(self):
        plan = json.loads(PLAN_FILE.read_text())
        if plan.get('task') != 'box_1_approach_probe':
            raise RuntimeError('Wrong approach plan')
        if plan.get('not_for_execution') is not True:
            raise RuntimeError('Expected original planning-only probe file')
        names = plan['joint_names']
        points = plan['waypoints']
        if len(names) != 6 or set(names) != set(UR5) or len(points) < 2:
            raise RuntimeError('Malformed UR5 trajectory')
        prev = -1.0
        for pt in points:
            t, q = float(pt['time']), pt['positions']
            if (not math.isfinite(t) or t <= prev or t < 0 or len(q) != 6
                    or not all(math.isfinite(float(v)) for v in q)):
                raise RuntimeError('Non-monotonic time or invalid waypoint')
            prev = t
        if prev <= 0:
            raise RuntimeError('Plan duration must be positive')
        if max(abs(float(a)-float(b)) for a,b in zip(points[0]['positions'], plan['start'])) > .02:
            raise RuntimeError('Plan waypoint start differs from saved start')
        if max(abs(float(a)-float(b)) for a,b in zip(points[-1]['positions'], plan['goal'])) > .02:
            raise RuntimeError('Plan waypoint goal differs from saved goal')
        if any(abs(float(a)-float(b)) > 1e-6 for a,b in zip(plan['target_palm_xyz'], (-.35, -.2, 1.02))):
            raise RuntimeError('Unexpected target palm pose')
        return plan

    def check_state(self, state):
        req = GetStateValidity.Request()
        req.group_name = 'both_arms'
        req.robot_state = RobotState()
        req.robot_state.joint_state.name = UR5 + UR7
        req.robot_state.joint_state.position = [float(state[n]) for n in UR5 + UR7]
        return self.request(self.valid, req).valid

    def run(self, execute, scale):
        assert_simulation()
        plan = self.load_plan()
        for service in (self.valid, self.scene):
            if not service.wait_for_service(timeout_sec=8):
                raise RuntimeError(f'MoveIt service unavailable: {service.srv_name}')
        if not self.action_client.wait_for_server(timeout_sec=8):
            raise RuntimeError('Gazebo UR5 trajectory controller action unavailable')
        if not self.wait(lambda: self.positions is not None, 10):
            raise RuntimeError('Combined 12-joint feedback unavailable')
        if time.monotonic() - self.last_state_time > 1.0:
            raise RuntimeError('Stale joint state')
        live = self.positions.copy()
        names = plan['joint_names']
        start_error = max(abs(live[n]-float(q)) for n,q in zip(names,plan['start']))
        print(f'UR5 current/saved start error: {start_error:.6f} rad')
        if start_error > .01:
            raise RuntimeError('UR5 moved since plan generation; re-run ur5_grasp_probe.py')
        if not self.check_state(live):
            raise RuntimeError('Current combined robot state invalid')

        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        scene = self.request(self.scene, request)
        objects = {o.id for o in scene.scene.world.collision_objects}
        if len(objects) < 14 or 'box_1__body__collision' not in objects:
            raise RuntimeError('MoveIt planning scene missing box_1 or expected 14 objects; reimport scene')
        print(f'Planning scene: {len(objects)} world objects (snapshot)')

        # Interpolate each saved segment, checking <= 0.01 rad max joint step.
        count = 0
        for a,b in zip(plan['waypoints'][:-1], plan['waypoints'][1:]):
            delta = max(abs(float(x)-float(y)) for x,y in zip(a['positions'], b['positions']))
            subdivisions = max(1, math.ceil(delta / .01),
                               math.ceil((float(b['time'])-float(a['time'])) / .05))
            for i in range(subdivisions + 1):
                alpha = i / subdivisions
                state = live.copy()
                state.update({n: float(x) + alpha*(float(y)-float(x))
                              for n,x,y in zip(names,a['positions'],b['positions'])})
                if not self.check_state(state):
                    raise RuntimeError(f'Combined collision found near waypoint {count}; do not execute')
                count += 1
        print(f'PASS: {count} sampled combined configurations; UR7e held stationary')
        print('NOTE: Static planning scene, not continuous collision verification or online collision guard.')
        print('NOTE: Plan approaches ABOVE the block, does NOT grasp or lower the palm.')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(names)
        for pt in plan['waypoints']:
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in pt['positions']]
            duration_ns = round(float(pt['time'])*scale*1e9)
            p.time_from_start.sec = duration_ns // 1_000_000_000
            p.time_from_start.nanosec = duration_ns % 1_000_000_000
            goal.trajectory.points.append(p)
        duration = float(plan['waypoints'][-1]['time'])*scale
        print(f'UR5 approach: {len(goal.trajectory.points)} points, slowed duration {duration:.2f}s')
        if not execute:
            print('DRY RUN PASSED: No movement commanded.')
            print('Execute in Gazebo only with --execute --ack SIMULATION_ONLY')
            return

        # Re-check feedback just before dispatch.
        if time.monotonic() - self.last_state_time > 1.0:
            raise RuntimeError('Joint feedback stale before execution')
        if max(abs(self.positions[n]-float(q)) for n,q in zip(names,plan['start'])) > .01:
            raise RuntimeError('Start pose changed during preflight')
        print('Sending UR5 approach to Gazebo controller...')
        future = self.action_client.send_goal_async(goal)
        if not self.wait(future.done, 8):
            raise RuntimeError('Controller acceptance timeout')
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('Gazebo controller rejected approach trajectory')
        result_future = handle.get_result_async()
        if not self.wait(result_future.done, duration + 20):
            handle.cancel_goal_async()
            raise RuntimeError('Controller timeout; inspect Gazebo')
        result = result_future.result()
        if (result is None or result.status != GoalStatus.STATUS_SUCCEEDED
                or result.result.error_code != 0):
            raise RuntimeError(f'Controller failed: {result}')
        self.wait(lambda: False, .4)
        err = max(abs(self.positions[n]-q) for n,q in zip(names,plan['goal']))
        print(f'UR5 controller: SUCCEEDED; final joint error: {err:.6f} rad')
        if err > .02:
            raise RuntimeError('Final joint error exceeds tolerance')

        # TF end-effector feedback, when global state publisher is running.
        xyz = None
        for _ in range(30):
            try:
                tf = self.tf_buffer.lookup_transform('world','ur5_gripper_palm',rclpy.time.Time())
                xyz = [tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z]
                break
            except Exception:
                rclpy.spin_once(self, timeout_sec=.1)
        if xyz is not None:
            target = plan['target_palm_xyz']
            dist = math.sqrt(sum((a-b)**2 for a,b in zip(xyz,target)))
            print(f'UR5 palm world xyz: {[round(v,4) for v in xyz]}')
            print(f'UR5 palm distance to target: {dist:.4f} m')
            if dist > .03:
                raise RuntimeError('Palm TF error >3 cm; verify robot model and tracking')
        else:
            print('WARNING: global TF unavailable; joint tracking passed but palm pose unverified')
        print('PASS: Gazebo approach completed. Box not grasped or moved.')
        (RESULTS/'ur5_box1_approach_execution.json').write_text(json.dumps({
            'success': True, 'box': 'box_1', 'samples_validated': count,
            'final_joint_error_rad': err, 'palm_world_xyz': xyz,
            'palm_target_world_xyz': plan['target_palm_xyz'],
            'motion_duration_seconds': duration}, indent=2))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--ack', default='')
    parser.add_argument('--scale', type=float, default=4.0,
                        help='Slowdown factor (2 to 8, default 4)')
    args = parser.parse_args()
    if args.execute and args.ack != 'SIMULATION_ONLY':
        parser.error('Execution requires --ack SIMULATION_ONLY')
    if not math.isfinite(args.scale) or not (2 <= args.scale <= 8):
        parser.error('Scale must be between 2 and 8')
    rclpy.init()
    node = Approach()
    try:
        node.run(args.execute,args.scale)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
