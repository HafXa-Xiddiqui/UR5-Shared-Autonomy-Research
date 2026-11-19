#!/usr/bin/env python3
"""SIMULATION ONLY: UR5 pick-and-place with verified MoveIt attachment.

Uses the user's existing combined MoveIt model, KDL IK, RRTConnect, and Gazebo
trajectory controllers. The gripper is fixed open. During carrying, box_1 is
repositioned using Gazebo set_pose, NOT constrained by physical gripper fingers.

Initial task: box_1 (-.35,-.2,.775) -> (-.18,-.30,.775), 5 cm cube.

Dry-run (default): validates approach and pre-grasp, does not move anything.
Execute: plans/checks each additional phase just before command.
All motion is SIMULATION ONLY. Not suitable for a physical robot.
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
from geometry_msgs.msg import PoseStamped, Pose
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import (RobotState, Constraints, JointConstraint,
                             PlanningScene, PlanningSceneComponents, CollisionObject,
                             AttachedCollisionObject)
from moveit_msgs.srv import (GetPositionIK, GetMotionPlan, GetStateValidity,
                             GetPlanningScene, ApplyPlanningScene)
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

PROJECT = Path(__file__).resolve().parents[2]
RESULTS = Path(__file__).resolve().parents[1] / 'results'
JOINT_SUFFIX = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
UR5 = [f'ur5_{j}' for j in JOINT_SUFFIX]
UR7 = [f'ur7e_{j}' for j in JOINT_SUFFIX]
BOX_NAME = 'box_1'
BOX_ID = 'box_1__body__collision'
BOX_INITIAL = (-0.35, -0.20, 0.775)
BOX_DEST = (-0.18, -0.30, 0.775)
BOX_EDGE = 0.05
PALM_LINK = 'ur5_gripper_palm'
WORLD_SERVICE = '/world/collaborative_pick_place/set_pose'
SAMPLE_RAD = .015
SAMPLE_TIME = .07


def quaternion_mult(a, b):
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b
    return (w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2,
            w1*w2 - x1*x2 - y1*y2 - z1*z2)


def quaternion_inverse(q):
    n2 = sum(v*v for v in q)
    if n2 < 1e-9:
        raise RuntimeError('Invalid TF quaternion')
    return tuple((-v if i < 3 else v)/n2 for i,v in enumerate(q))


def rotate(q, v):
    qn = math.sqrt(sum(x*x for x in q))
    q = tuple(x/qn for x in q)
    r = quaternion_mult(quaternion_mult(q, (v[0],v[1],v[2],0)), quaternion_inverse(q))
    return r[:3]


def pose_from_xyz_quat(xyz, quat):
    p = Pose()
    p.position.x, p.position.y, p.position.z = [float(x) for x in xyz]
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = [float(x) for x in quat]
    return p


def verify_simulation():
    if os.environ.get('ROS_DOMAIN_ID') != '47':
        raise RuntimeError('Refusing to run without ROS_DOMAIN_ID=47')
    check = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True, timeout=10)
    if check.returncode or WORLD_SERVICE not in check.stdout.splitlines():
        raise RuntimeError('Expected Gazebo collaborative_pick_place scene is not running')
    check = subprocess.run(['ros2','node','list'], capture_output=True, text=True, timeout=12)
    if check.returncode:
        raise RuntimeError('Cannot verify controller managers')
    names = check.stdout.splitlines()
    for n in ('/ur5/controller_manager','/ur7e/controller_manager'):
        if names.count(n) != 1:
            raise RuntimeError(f'Expected ONE {n}; found {names.count(n)}')
    if names.count('/dual_robot_state_publisher') != 1:
        raise RuntimeError('Expected exactly ONE /dual_robot_state_publisher (global TF)')


class PickPlace(Node):
    def __init__(self, scale):
        super().__init__('ur5_box1_pick_place_simulation')
        self.scale = scale
        self.states = None
        self.last_feedback = 0.0
        self.create_subscription(JointState, '/joint_states', self.on_state, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.ik = self.create_client(GetPositionIK, '/compute_ik')
        self.planner = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.valid = self.create_client(GetStateValidity, '/check_state_validity')
        self.get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.apply_scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.action = ActionClient(self, FollowJointTrajectory,
                                   '/ur5/joint_trajectory_controller/follow_joint_trajectory')
        self.orientation = None
        self.rel_pos = None
        self.rel_quat = None
        self.box_following = False
        self.box_in_scene_attached = False
        self.stage_log = []

    def on_state(self, msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            return
        s = dict(zip(msg.name, msg.position))
        if all(n in s and math.isfinite(s[n]) for n in UR5 + UR7):
            self.states = s
            self.last_feedback = time.monotonic()

    def spin_until(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.04)
            if predicate():
                return True
        return predicate()

    def request(self, client, req, timeout=30):
        f = client.call_async(req)
        if not self.spin_until(f.done, timeout) or f.result() is None:
            raise RuntimeError(f'MoveIt service timeout/failure: {client.srv_name}')
        return f.result()

    def wait_for_ready(self):
        for cli in (self.ik, self.planner, self.valid, self.get_scene, self.apply_scene):
            if not cli.wait_for_service(timeout_sec=10):
                raise RuntimeError(f'Required service not found: {cli.srv_name}')
        if not self.action.wait_for_server(timeout_sec=10):
            raise RuntimeError('UR5 Gazebo trajectory action server unavailable')
        if not self.spin_until(lambda: self.states is not None, 12):
            raise RuntimeError('Combined 12-joint feedback missing')
        self.assert_fresh()
        self.assert_scene(False)
        self.assert_current_valid()
        (base_xyz, _) = self.tf_pose('ur5_base_link')
        if math.dist(base_xyz, (-.8, 0.0, .70)) > .015:
            raise RuntimeError(f'Global TF mount position mismatch: {base_xyz}')
        _, self.orientation = self.tf_pose(PALM_LINK)
        print('PASS: simulation, 12 joints, global TF, planning scene, controller')
        print('UR5 palm orientation:', tuple(round(x,4) for x in self.orientation))

    def assert_fresh(self):
        if self.states is None or time.monotonic()-self.last_feedback > 1.5:
            raise RuntimeError('Missing/stale 12-joint feedback')

    def tf_pose(self, frame):
        found = None
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            try:
                found = self.tf_buffer.lookup_transform('world', frame, rclpy.time.Time())
                break
            except Exception:
                rclpy.spin_once(self, timeout_sec=.08)
        if found is None:
            raise RuntimeError(f'TF unavailable world -> {frame}')
        t, q = found.transform.translation, found.transform.rotation
        return ((t.x,t.y,t.z),(q.x,q.y,q.z,q.w))

    @staticmethod
    def state_msg(state, diff=False):
        r = RobotState()
        r.is_diff = diff
        r.joint_state.name = UR5 + UR7
        r.joint_state.position = [float(state[n]) for n in UR5 + UR7]
        return r

    def assert_scene(self, attached):
        req = GetPlanningScene.Request()
        req.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES |
                                     PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        scene = self.request(self.get_scene, req, 10).scene
        world_ids = {o.id for o in scene.world.collision_objects}
        attached_ids = {o.object.id for o in scene.robot_state.attached_collision_objects}
        if attached:
            if BOX_ID not in attached_ids or BOX_ID in world_ids:
                raise RuntimeError('Expected box_1 to be attached in MoveIt, absent from world')
            if len(world_ids) < 13:
                raise RuntimeError(f'MoveIt world unexpectedly small: {len(world_ids)}')
        else:
            if BOX_ID not in world_ids or BOX_ID in attached_ids or len(world_ids) < 14:
                raise RuntimeError(f'Expected world box_1 and >=14 objects; got {len(world_ids)}, attached {attached_ids}')
        return scene

    def state_valid(self, state, attached=None):
        if attached is None:
            attached = self.box_in_scene_attached
        req = GetStateValidity.Request()
        req.group_name = 'both_arms'
        req.robot_state = self.state_msg(state, diff=attached)
        return self.request(self.valid, req, 10).valid

    def assert_current_valid(self):
        self.assert_fresh()
        if not self.state_valid(dict(self.states)):
            raise RuntimeError('Current combined robot state invalid in MoveIt')

    def solve_ik(self, xyz, seed, attached=False):
        req = GetPositionIK.Request()
        ik = req.ik_request
        ik.group_name = 'ur5_arm'
        ik.ik_link_name = PALM_LINK
        ik.robot_state = self.state_msg(seed, diff=attached)
        ik.avoid_collisions = True
        ik.timeout.sec = 3
        pose = PoseStamped()
        pose.header.frame_id = 'world'
        pose.pose = pose_from_xyz_quat(xyz, self.orientation)
        ik.pose_stamped = pose
        response = self.request(self.ik, req, 12)
        if response.error_code.val != 1:
            return None
        answer = dict(zip(response.solution.joint_state.name,
                          response.solution.joint_state.position))
        if not all(n in answer and math.isfinite(answer[n]) for n in UR5):
            return None
        combined = dict(seed)
        combined.update({n:answer[n] for n in UR5})
        if not self.state_valid(combined, attached):
            return None
        return {n:answer[n] for n in UR5}

    def plan_to(self, xyz, start, label, attached=False):
        goal = self.solve_ik(xyz, start, attached=attached)
        if goal is None:
            print(f'  {label}: no valid IK at {tuple(round(x,3) for x in xyz)}')
            return None
        req = GetMotionPlan.Request()
        m = req.motion_plan_request
        m.group_name = 'ur5_arm'
        m.planner_id = 'RRTConnectkConfigDefault'
        m.allowed_planning_time = 9.0
        m.num_planning_attempts = 3
        m.max_velocity_scaling_factor = .1
        m.max_acceleration_scaling_factor = .1
        m.start_state = self.state_msg(start, diff=attached)
        c = Constraints()
        for n, v in goal.items():
            j = JointConstraint()
            j.joint_name = n
            j.position = float(v)
            j.tolerance_above = .001
            j.tolerance_below = .001
            j.weight = 1.0
            c.joint_constraints.append(j)
        m.goal_constraints = [c]
        response = self.request(self.planner, req, 28).motion_plan_response
        if response.error_code.val != 1:
            print(f'  {label}: RRTConnect failed ({response.error_code.val})')
            return None
        traj = response.trajectory.joint_trajectory
        if not traj.points or set(traj.joint_names) != set(UR5):
            return None
        names = list(traj.joint_names)
        points = []
        last = -1.0
        for p in traj.points:
            t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            if t <= last or len(p.positions) != 6:
                raise RuntimeError(f'{label}: invalid path timing/shape')
            last = t
            points.append({'time':t,'positions':[float(v) for v in p.positions]})
        if last <= 0:
            raise RuntimeError(f'{label}: zero duration plan')
        return {'label':label,'palm_xyz':list(xyz),'joint_names':names,'points':points,
                'start': [start[n] for n in names],
                'goal': [goal[n] for n in names],
                'planning_seconds':float(response.planning_time)}

    def validate_plan(self, plan, other_state, attached=False):
        count = 0
        for a,b in zip(plan['points'][:-1],plan['points'][1:]):
            dq = max(abs(y-x) for x,y in zip(a['positions'],b['positions']))
            dt = b['time']-a['time']
            sub = max(1, math.ceil(dq/SAMPLE_RAD), math.ceil(dt/SAMPLE_TIME))
            for i in range(sub+1):
                alpha=i/sub
                st = dict(other_state)
                st.update({n:x+alpha*(y-x) for n,x,y in
                           zip(plan['joint_names'], a['positions'], b['positions'])})
                if not self.state_valid(st, attached):
                    raise RuntimeError(f'{plan["label"]}: sampled collision at segment {count}')
                count+=1
        print(f'  {plan["label"]}: RRTConnect {len(plan["points"])} waypoints; {count} sampled valid states')
        return count

    def state_from_plan(self, plan, start):
        s=dict(start)
        s.update(zip(plan['joint_names'],plan['goal']))
        return s

    def gazebo_pose(self, xyz, quat=(0.,0.,0.,1.)):
        x,y,z = xyz
        qx,qy,qz,qw = quat
        req = ('name: "box_1", position: {x: %.7f, y: %.7f, z: %.7f}, '
               'orientation: {x: %.7f, y: %.7f, z: %.7f, w: %.7f}'
               % (x,y,z,qx,qy,qz,qw))
        p = subprocess.run(['gz','service','-s',WORLD_SERVICE,
                            '--reqtype','gz.msgs.Pose', '--reptype','gz.msgs.Boolean',
                            '--timeout','2200','--req',req],
                           capture_output=True,text=True,timeout=4)
        if p.returncode or 'data: true' not in p.stdout:
            raise RuntimeError('Gazebo rejected box pose update: '+(p.stderr or p.stdout)[-280:])

    def set_grasp_relative_transform(self):
        palm, quat = self.tf_pose(PALM_LINK)
        v = tuple(b-p for b,p in zip(BOX_INITIAL,palm))
        self.rel_pos = rotate(quaternion_inverse(quat),v)
        self.rel_quat = quaternion_inverse(quat)  # box initially unrotated
        print('Virtual grasp offset in palm frame:',tuple(round(x,3) for x in self.rel_pos))

    def estimated_box_pose(self):
        palm, quat = self.tf_pose(PALM_LINK)
        delta=rotate(quat, self.rel_pos)
        xyz=tuple(a+b for a,b in zip(palm, delta))
        q=quaternion_mult(quat,self.rel_quat)
        return xyz,q

    def follow_box_once(self):
        xyz,q = self.estimated_box_pose()
        self.gazebo_pose(xyz,q)

    def execute_plan(self, plan, attachment=False, follow=False):
        self.assert_fresh()
        err=max(abs(self.states[n]-v) for n,v in zip(plan['joint_names'],plan['start']))
        if err>.015:
            raise RuntimeError(f'{plan["label"]}: start changed ({err:.4f}rad); replan')
        self.assert_scene(attachment)
        if not self.state_valid(self.states,attachment):
            raise RuntimeError(f'{plan["label"]}: current combined state invalid')
        self.validate_plan(plan,dict(self.states),attachment)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = plan['joint_names']
        for wp in plan['points']:
            t=round(wp['time']*self.scale*1e9)
            point=JointTrajectoryPoint()
            point.positions=wp['positions']
            point.time_from_start.sec=t//1_000_000_000
            point.time_from_start.nanosec=t%1_000_000_000
            goal.trajectory.points.append(point)
        duration=plan['points'][-1]['time']*self.scale
        print(f'EXECUTING {plan["label"]}: {duration:.1f}s, UR7e stationary')
        send=self.action.send_goal_async(goal)
        if not self.spin_until(send.done, 10):
            raise RuntimeError('UR5 controller did not respond')
        handle=send.result()
        if not handle or not handle.accepted:
            raise RuntimeError('UR5 controller rejected goal')
        future=handle.get_result_async()
        deadline=time.monotonic()+duration+25
        next_update=time.monotonic()
        failures=0
        while not future.done() and time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.025)
            if follow and time.monotonic()>=next_update:
                try:
                    self.follow_box_once()
                    failures=0
                except Exception as exc:
                    failures+=1
                    print(f'WARNING: block follow update failed: {exc}')
                    if failures>=3:
                        handle.cancel_goal_async()
                        raise RuntimeError('Lost Gazebo block follower; motion cancelled (not safety-rated)')
                next_update=time.monotonic()+.10
        if not future.done():
            handle.cancel_goal_async()
            raise RuntimeError('UR5 controller timed out')
        result=future.result()
        if (result is None or result.status!=GoalStatus.STATUS_SUCCEEDED
                or result.result.error_code!=0):
            raise RuntimeError(f'UR5 controller failed: {result}')
        self.spin_until(lambda:False,.3)
        err=max(abs(self.states[n]-v) for n,v in zip(plan['joint_names'],plan['goal']))
        if err>.03:
            raise RuntimeError(f'UR5 final error {err:.4f}rad')
        palm,_=self.tf_pose(PALM_LINK)
        dist=math.dist(palm,plan['palm_xyz'])
        if dist>.035:
            raise RuntimeError(f'UR5 palm missed target by {dist:.3f}m')
        if follow:
            self.follow_box_once()
        print(f'PASS {plan["label"]}: joint error {err:.5f}rad, palm error {dist:.4f}m')
        self.stage_log.append({'stage':plan['label'],'duration_s':duration,
                               'joint_error':err,'palm_error_m':dist})

    def _box_scene_state(self):
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_NAMES |
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        )
        scene = self.request(self.get_scene, request, 10).scene
        world_ids = {obj.id for obj in scene.world.collision_objects}
        attached = [obj for obj in scene.robot_state.attached_collision_objects
                    if obj.object.id == BOX_ID]
        if len(attached) > 1:
            raise RuntimeError('MoveIt has multiple attached instances of box_1')
        return world_ids, attached

    def attach_in_moveit(self):
        """Attach the *actual* imported object, and verify the final scene.

        An ApplyPlanningScene service response alone is insufficient here: the
        preceding experiment returned success=False but the object ended up
        attached. Readback is required to identify partial scene updates.
        """
        world_ids, attached = self._box_scene_state()
        if attached:
            if BOX_ID in world_ids or attached[0].link_name != PALM_LINK:
                raise RuntimeError('Pre-existing box attachment is inconsistent; '
                                   'do not run a new trajectory')
            self.box_in_scene_attached = True
            self.assert_scene(True)
            self.assert_current_valid()
            print('PASS: existing MoveIt attachment verified on', PALM_LINK)
            return
        if BOX_ID not in world_ids:
            raise RuntimeError('box_1 is neither a world nor an attached object')
        if self.rel_pos is None or self.rel_quat is None:
            raise RuntimeError('Virtual-grasp relative pose is not initialized')

        # One atomic diff is preferable to an intermediate scene where the
        # block is absent.  The original combined operation updated the scene
        # despite a false service success flag: check the result by readback.
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        remove = CollisionObject()
        remove.id = BOX_ID
        remove.header.frame_id = 'world'
        remove.operation = CollisionObject.REMOVE
        scene.world.collision_objects.append(remove)

        item = AttachedCollisionObject()
        item.link_name = PALM_LINK
        item.touch_links = [PALM_LINK, 'ur5_gripper_finger_left',
                            'ur5_gripper_finger_right']
        item.object.id = BOX_ID
        item.object.header.frame_id = PALM_LINK
        item.object.operation = CollisionObject.ADD
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [BOX_EDGE, BOX_EDGE, BOX_EDGE]
        item.object.primitives.append(primitive)
        item.object.primitive_poses.append(
            pose_from_xyz_quat(self.rel_pos, self.rel_quat))
        scene.robot_state.attached_collision_objects.append(item)

        req = ApplyPlanningScene.Request()
        req.scene = scene
        reply = self.request(self.apply_scene, req, 12)
        world_ids, attached = self._box_scene_state()
        correct = (BOX_ID not in world_ids and len(attached) == 1
                   and attached[0].link_name == PALM_LINK
                   and len(attached[0].object.primitives) == 1)
        if not correct:
            raise RuntimeError(
                'MoveIt attachment not verified: '
                f'service_success={reply.success}, '
                f'world_has_box={BOX_ID in world_ids}, '
                f'attached_links={[a.link_name for a in attached]}. '
                'Do not re-run the full task; inspect this scene state first.')
        if not reply.success:
            print('WARNING: ApplyPlanningScene returned success=False, '
                  'but scene readback confirms correct attachment')
        self.box_in_scene_attached = True
        self.assert_scene(True)
        self.assert_current_valid()
        print('PASS: box_1 attached to UR5 palm in MoveIt')

    def release_in_moveit(self):
        scene=PlanningScene()
        scene.is_diff=True
        scene.robot_state.is_diff=True
        item=AttachedCollisionObject()
        item.link_name=PALM_LINK
        item.object.id=BOX_ID
        item.object.operation=CollisionObject.REMOVE
        scene.robot_state.attached_collision_objects.append(item)
        world=CollisionObject()
        world.id=BOX_ID
        world.header.frame_id='world'
        world.operation=CollisionObject.ADD
        primitive=SolidPrimitive()
        primitive.type=SolidPrimitive.BOX
        primitive.dimensions=[BOX_EDGE]*3
        world.primitives.append(primitive)
        world.primitive_poses.append(pose_from_xyz_quat(BOX_DEST,(0,0,0,1)))
        scene.world.collision_objects.append(world)
        req=ApplyPlanningScene.Request()
        req.scene=scene
        reply = self.request(self.apply_scene,req,12)
        world_ids, attached = self._box_scene_state()
        if BOX_ID not in world_ids or attached:
            raise RuntimeError(
                f'MoveIt release not verified: success={reply.success}, '
                f'world_has_box={BOX_ID in world_ids}, '
                f'attached_links={[a.link_name for a in attached]}. '
                'Stop here; do not repeat the pick-and-place run.')
        if not reply.success:
            print('WARNING: release service returned success=False, '
                  'but scene readback confirms world object restored')
        self.box_in_scene_attached=False
        self.assert_scene(False)
        print('PASS: box_1 released to new world position in MoveIt')

    def plan_one(self, label, xyz, attached=False):
        self.assert_fresh()
        plan=self.plan_to(xyz,dict(self.states),label,attached=attached)
        if plan is None:
            raise RuntimeError(f'Cannot plan {label} to {xyz}; no robot motion commanded in this stage')
        self.validate_plan(plan,dict(self.states),attached)
        return plan

    def run(self, execute, resume_after_lift=False):
        verify_simulation()
        self.wait_for_ready()
        print('TASK box_1:',BOX_INITIAL,'->',BOX_DEST)
        print('Fixed-open fingers; *virtual grasp*, not a physical grasp.')
        if resume_after_lift:
            if not execute:
                raise RuntimeError('--resume-after-lift requires --execute')
            palm, quat = self.tf_pose(PALM_LINK)
            expected = (BOX_INITIAL[0], BOX_INITIAL[1], 0.97)
            distance = math.dist(palm, expected)
            print(f'Resume initial-lift check: palm={palm}, distance={distance:.4f}m')
            if distance > .035:
                raise RuntimeError('Robot is not at the post-initial-lift pose. '
                                   'No motion or block manipulation performed.')
            # Original grasp was made when palm height was 0.90 m and box center
            # was at z=0.775 m. Maintain that ORIGINAL palm-to-box transform.
            # Do not recompute it from BOX_INITIAL and the now-lifted palm.
            self.rel_pos = rotate(quaternion_inverse(quat), (0., 0., -.125))
            self.rel_quat = quaternion_inverse(quat)
            print('Restoring virtual block position at the lifted pose (Gazebo only)')
            self.follow_box_once()
            self.box_following = True
            self.attach_in_moveit()
            grasp_z = .90
        elif not execute:
            print('\nDRY RUN: planning approach and near-grasp only; later phases checked during execution.')
            start=dict(self.states)
            approach=self.plan_to((BOX_INITIAL[0],BOX_INITIAL[1],1.02),start,'approach')
            if approach is None:
                raise RuntimeError('Cannot plan safe approach')
            self.validate_plan(approach,start)
            state=self.state_from_plan(approach,start)
            for h in (.90,.92,.94,.96):
                p=self.plan_to((BOX_INITIAL[0],BOX_INITIAL[1],h),state,'pregrasp')
                if p:
                    self.validate_plan(p,state)
                    print(f'PASS: approach and pregrasp (palm z={h:.2f} m)')
                    print('DRY RUN PASSED. No robot or block movement commanded.')
                    print('Execution: python3 multi_robot_shared_autonomy/scripts/ur5_pick_place.py --execute --ack SIMULATION_ONLY')
                    return
            raise RuntimeError('No collision-free pregrasp solution. Nothing moved.')

        else:
            # Every stage is planned again from current feedback, and validated before dispatch.
            approach=self.plan_one('approach',(BOX_INITIAL[0],BOX_INITIAL[1],1.02))
            self.execute_plan(approach)
            self.assert_current_valid()
            pregrasp=None
            for h in (.90,.92,.94,.96):
                p=self.plan_to((BOX_INITIAL[0],BOX_INITIAL[1],h),dict(self.states),'pregrasp')
                if p:
                    self.validate_plan(p,dict(self.states))
                    pregrasp=(h,p)
                    break
            if pregrasp is None:
                raise RuntimeError('No safe pregrasp, UR5 remains at approach pose')
            grasp_z,p=pregrasp
            self.execute_plan(p)
            print('Engaging virtual grasp. Object follows UR5 via Gazebo pose updates.')
            self.set_grasp_relative_transform()
            self.box_following=True
            self.follow_box_once()
    
            # Short initial lift: MoveIt still represents box_1 at its original world
            # pose. The carried box is *not* collision-checked as an attachment here.
            # This limited stage only moves upward at a fixed XY, then the box is
            # attached explicitly to the MoveIt planning scene for all transfers.
            initial_lift=self.plan_one('initial_lift',(BOX_INITIAL[0],BOX_INITIAL[1],grasp_z+.07))
            self.execute_plan(initial_lift, follow=True)
            self.attach_in_moveit()
    
        higher=self.plan_one('lift_clear',(BOX_INITIAL[0],BOX_INITIAL[1],1.07),attached=True)
        self.execute_plan(higher,attachment=True,follow=True)
        transfer=self.plan_one('transfer',(BOX_DEST[0],BOX_DEST[1],1.07),attached=True)
        self.execute_plan(transfer,attachment=True,follow=True)
        place_z=grasp_z+.07
        lower=self.plan_one('place_above',(BOX_DEST[0],BOX_DEST[1],place_z),attached=True)
        self.execute_plan(lower,attachment=True,follow=True)

        print('Virtual release: returning box_1 to tabletop height at destination')
        # No Gazebo dynamic constraint is present: position release directly.
        self.box_following=False
        self.gazebo_pose(BOX_DEST,(0,0,0,1))
        self.release_in_moveit()
        retreat=self.plan_one('retreat',(BOX_DEST[0],BOX_DEST[1],1.07))
        self.execute_plan(retreat)
        self.gazebo_pose(BOX_DEST,(0,0,0,1))

        RESULTS.mkdir(parents=True,exist_ok=True)
        out=RESULTS/'ur5_box1_pick_place_report.json'
        out.write_text(json.dumps({'status':'COMPLETED_SIMULATION_ONLY',
            'grasp':'virtual_pose_follow_not_physical','start':BOX_INITIAL,
            'destination':BOX_DEST,'pregrasp_palm_z':grasp_z,
            'stages':self.stage_log},indent=2))
        print('\nPASS: UR5 simulated pick-and-place sequence completed')
        print('Saved:',out)
        print('NOT tested: physical grasp, continuous collision safety, dynamic collision guard.')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--execute', action='store_true', help='Command Gazebo ONLY')
    parser.add_argument('--resume-after-lift', action='store_true', help='Only resume from verified post-lift pose')
    parser.add_argument('--ack', default='')
    parser.add_argument('--scale',type=float,default=3.0,
                        help='Slowdown relative to MoveIt path (2..8; default 3)')
    args=parser.parse_args()
    if args.resume_after_lift and not args.execute:
        parser.error('--resume-after-lift requires --execute')
    if args.execute and args.ack!='SIMULATION_ONLY':
        parser.error('Execution requires --ack SIMULATION_ONLY')
    if not (math.isfinite(args.scale) and 2<=args.scale<=8):
        parser.error('--scale must be in [2,8]')
    rclpy.init()
    node=PickPlace(args.scale)
    try:
        node.run(args.execute, args.resume_after_lift)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
