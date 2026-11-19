#!/usr/bin/env python3
"""UR5 + UR7e: two-block pick/place and collision-aware coordinated transfer.

ROS 2 Jazzy / MoveIt 2 / Gazebo Harmonic -- SIMULATION ONLY.

Requires the existing six-arm-joint shared cell, dual_moveit.launch.py, and
working STATIC/KINEMATIC box_1 virtual grasp. This addon also makes box_4 static
using --prepare-world; it does not change URDFs or ROS controllers.

Stages:
  UR5 picks box_1; UR7e picks box_4 (sequential for simplicity)
  each box is represented as an attached MoveIt collision object
  both arms independently plan a transfer into the shared table region
  combined time-sampled validation detects any simultaneous conflicts
  resolve conflict by temporal repair or task-preserving RRT detour
  execute coordinated transfer, then place/release/retreat sequentially

This is OFFLINE coordinated motion planning, not yet online shared autonomy.
There is no continuous collision certificate or hardware-rated safety system.

Usage (from MultiRobot_Collaboration, with simulator STOPPED):
  python3 multi_robot_shared_autonomy/scripts/dual_robot_shared_pick_place.py --prepare-world
  python3 start_multi_robot_sim_v2.py
Then, another terminal (ROS_DOMAIN_ID=47):
  python3 multi_robot_shared_autonomy/scripts/dual_robot_shared_pick_place.py
  python3 multi_robot_shared_autonomy/scripts/dual_robot_shared_pick_place.py --execute --ack SIMULATION_ONLY
"""

import argparse
import json
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import time
from datetime import datetime
from dataclasses import dataclass

import coordination_utils as cu

ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = ROOT / 'multi_robot_shared_autonomy' / 'scripts'
RESULTS = ROOT / 'multi_robot_shared_autonomy' / 'results'
WORLD_SDF = ROOT / 'collaborative_robot_cell_dynamic/generated/pick_place_two_robots_dynamic.sdf'
WORLD_GEN = ROOT / 'collaborative_robot_cell_dynamic/scripts/build_dynamic_world.py'
WORLD_SERVICE = '/world/collaborative_pick_place/set_pose'
JOINT_SUFFIX = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
ROBOTS = ('ur5', 'ur7e')
JOINTS = {r: [f'{r}_{j}' for j in JOINT_SUFFIX] for r in ROBOTS}
ALL_JOINTS = JOINTS['ur5'] + JOINTS['ur7e']
EDGE = .05
# Avoid occupied original block slots. These placements form a shared-workspace
# demonstration, NOT a physical hand-to-hand transfer.
BOX = {
    'ur5': {'model': 'box_1', 'id': 'box_1__body__collision',
            'home': (-.35, -.20, .775), 'dest': (-.18, .15, .775),
            'palm': 'ur5_gripper_palm', 'base': (-.8, 0., .70)},
    'ur7e': {'model': 'box_4', 'id': 'box_4__body__collision',
             'home': (.35, -.20, .775), 'dest': (.18, .15, .775),
             'palm': 'ur7e_gripper_palm', 'base': (.8, 0., .70)},
}
HOME_JOINTS = (0., -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.)
URDF = ROOT / 'multi_robot_shared_autonomy' / 'config' / 'dual_robot.urdf'
RUNS = RESULTS / 'runs'

# v2 timing/planning profile.  'legacy' reproduces the v1 behaviour exactly
# (single IK seed, no retries, 10 % MoveIt scaling, time stretch 3-4x) and is
# kept for before/after benchmarks (--legacy-planning).
PROFILE_DEFAULTS = {
    'vel_scale': 0.5, 'acc_scale': 0.5,             # free motion (MoveIt TOTG)
    'carry_vel_scale': 0.25, 'carry_acc_scale': 0.25,  # while a box follows the palm
    'ik_seeds': 6, 'plan_retries': 3, 'ik_timeout': 0.5,
    'follow_period': 0.05, 'reuse_validated_plans': True,
    'check_max_dq': 0.015,
}
LEGACY_PROFILE = {
    'vel_scale': 0.10, 'acc_scale': 0.10, 'carry_vel_scale': 0.10, 'carry_acc_scale': 0.10,
    'ik_seeds': 1, 'plan_retries': 1, 'ik_timeout': 3.0,
    'follow_period': 0.12, 'reuse_validated_plans': False,
    'check_max_dq': 0.015,
}


def add_common_args(ap, default_scale=1.0):
    """CLI options shared by dual_robot_shared_pick_place.py and the repair demo."""
    ap.add_argument('--scale', type=float, default=default_scale,
                    help='Extra slowdown of MoveIt timing [1,8]. v1 used 3-4; v2 default 1 (timing comes from --vel/acc-scale)')
    ap.add_argument('--vel-scale', type=float, default=PROFILE_DEFAULTS['vel_scale'],
                    help='MoveIt max_velocity_scaling_factor for free motion (0,1]')
    ap.add_argument('--acc-scale', type=float, default=PROFILE_DEFAULTS['acc_scale'],
                    help='MoveIt max_acceleration_scaling_factor for free motion (0,1]')
    ap.add_argument('--carry-vel-scale', type=float, default=PROFILE_DEFAULTS['carry_vel_scale'],
                    help='Velocity scaling while a box is carried (kinematic follower) (0,1]')
    ap.add_argument('--carry-acc-scale', type=float, default=PROFILE_DEFAULTS['carry_acc_scale'])
    ap.add_argument('--ik-seeds', type=int, default=PROFILE_DEFAULTS['ik_seeds'],
                    help='KDL IK seeds per target; the closest collision-free branch is used [1,20]')
    ap.add_argument('--plan-retries', type=int, default=PROFILE_DEFAULTS['plan_retries'],
                    help='Bounded RRTConnect retries for retryable failures [1,6]')
    ap.add_argument('--seed', type=int, default=2026, help='Python RNG seed (IK seeds). OMPL randomness is internal to move_group')
    ap.add_argument('--legacy-planning', action='store_true',
                    help='Reproduce v1 planning/timing exactly (for before/after comparison)')


def validate_common_args(ap, args):
    if not math.isfinite(args.scale) or not 1. <= args.scale <= 8.:
        ap.error('--scale must be 1..8')
    for name in ('vel_scale', 'acc_scale', 'carry_vel_scale', 'carry_acc_scale'):
        v = getattr(args, name)
        if not math.isfinite(v) or not 0. < v <= 1.:
            ap.error(f'--{name.replace("_", "-")} must be in (0, 1]')
    if not 1 <= args.ik_seeds <= 20:
        ap.error('--ik-seeds must be 1..20')
    if not 1 <= args.plan_retries <= 6:
        ap.error('--plan-retries must be 1..6')


def prepare_world():
    """Add static box_4 to the working generator; backup and rebuild safely.

    Only intended for the user's STABLE_BOX_FOLLOW_NO_GRAVITY_V1 setup.
    Requires a stopped simulator; does not touch any robot geometry.
    """
    import ast
    import xml.etree.ElementTree as ET
    if not WORLD_GEN.is_file():
        raise RuntimeError(f'Missing world generator: {WORLD_GEN}')
    s = WORLD_GEN.read_text()
    if 'STABLE_BOX_FOLLOW_NO_GRAVITY_V1' not in s:
        raise RuntimeError('First restore the working static-box_1 setup; refusing unknown world generator.')
    marker = '# DUAL_BLOCK_EXCHANGE_STATIC_BOX4_V1'
    backup = None
    if marker not in s:
        anchor = '    # Shared-workspace experimental mounting positions.\n'
        if s.count(anchor) != 1:
            raise RuntimeError('Cannot safely locate insertion point in build_dynamic_world.py')
        patch = '''    # DUAL_BLOCK_EXCHANGE_STATIC_BOX4_V1: kinematic virtual grasp for UR7e.
    # Matches existing static box_1. No dynamic grasp physics is simulated.
    second_box = world.find("./model[@name='box_4']")
    if second_box is None:
        raise RuntimeError('Missing box_4 from source world')
    second_static = second_box.find('static')
    if second_static is None:
        second_static = ET.Element('static')
        second_box.insert(0, second_static)
    second_static.text = 'true'

'''
        new = s.replace(anchor, patch + anchor)
        ast.parse(new)
        backup = WORLD_GEN.with_name(WORLD_GEN.name + '.before_dual_exchange_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
        shutil.copy2(WORLD_GEN, backup)
        WORLD_GEN.write_text(new)
        print('[PREPARE] Backed up generator:', backup)
    else:
        print('[PREPARE] Static box_4 generator patch already installed.')

    try:
        p = subprocess.run([sys.executable, str(WORLD_GEN)], cwd=ROOT,
                           capture_output=True, text=True, timeout=60)
        if p.returncode:
            raise RuntimeError('World generation failed:\n' + p.stdout[-1200:] + p.stderr[-1200:])
        world = ET.parse(WORLD_SDF).getroot()
        for model_name in ('box_1', 'box_4'):
            model = world.find(f".//world/model[@name='{model_name}']")
            if model is None or model.findtext('static', default='false').strip() != 'true':
                raise RuntimeError(f'{model_name} is not static in generated world; do not launch.')
        for model_name in ('ur5_left', 'ur7e_right'):
            model = world.find(f".//world/model[@name='{model_name}']")
            if model is None:
                raise RuntimeError(f'Missing robot {model_name} in generated SDF')
            if any('DetachableJoint' in pl.get('name','') for pl in model.findall('plugin')):
                raise RuntimeError('Old experimental DetachableJoint plugin still in world')
            if len(model.find('ros2_control').findall('joint')) != 6:
                raise RuntimeError(f'{model_name}: unexpected arm controller joints')
    except Exception:
        if backup is not None:
            shutil.copy2(backup, WORLD_GEN)
            print('[ROLLBACK] World generator restored:', backup)
        raise
    print('PASS: both blocks static, six arm joints per robot, no detachable-joint plugin.')
    print('Restart the supervisor to load this updated world.')


def quat_mul(a, b):
    x,y,z,w=a; X,Y,Z,W=b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def quat_inv(q):
    n=sum(v*v for v in q)
    if n < 1e-10: raise RuntimeError('Invalid quaternion')
    return tuple((-v if i<3 else v)/n for i,v in enumerate(q))


def rot(q,v):
    a=quat_mul(quat_mul(q, (v[0],v[1],v[2],0.)),quat_inv(q))
    return a[:3]


def pose(xyz, quat=(0.,0.,0.,1.)):
    from geometry_msgs.msg import Pose
    p=Pose()
    p.position.x,p.position.y,p.position.z = [float(x) for x in xyz]
    p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w = [float(x) for x in quat]
    return p


def path_interp(p,t):
    pts=p['points']
    if t <= pts[0]['time']: return dict(zip(p['joint_names'], pts[0]['positions']))
    if t >= pts[-1]['time']: return dict(zip(p['joint_names'], pts[-1]['positions']))
    lo,hi=0,len(pts)-1
    while hi-lo>1:
        mid=(lo+hi)//2
        if pts[mid]['time']<=t:lo=mid
        else:hi=mid
    a,b=pts[lo],pts[hi]
    alpha=(t-a['time'])/(b['time']-a['time'])
    return {n:x+alpha*(y-x) for n,x,y in zip(p['joint_names'],a['positions'],b['positions'])}


def combine_paths(p1,p2):
    """Preserve a planned detour prefix and append the goal-preserving suffix."""
    names=p1['joint_names']
    assert set(names)==set(p2['joint_names'])
    first_end=dict(zip(names,p1['points'][-1]['positions']))
    second_begin=dict(zip(p2['joint_names'],p2['points'][0]['positions']))
    if max(abs(first_end[n]-second_begin[n]) for n in names) > .015:
        raise RuntimeError('Detour plan discontinuity')
    offset=p1['points'][-1]['time']
    start_t=p2['points'][0]['time']
    joined=[dict(time=x['time'],positions=list(x['positions'])) for x in p1['points']]
    for x in p2['points'][1:]:
        t=offset+x['time']-start_t
        if t <= joined[-1]['time']: raise RuntimeError('Nonmonotonic detour join')
        ordered=dict(zip(p2['joint_names'],x['positions']))
        joined.append({'time':t,'positions':[ordered[n] for n in names]})
    return {'robot':p1['robot'], 'label':p1['label']+'+detour',
            'joint_names':names,'start':list(p1['start']),
            'goal':[joined[-1]['positions'][i] for i in range(6)],
            'points':joined,'palm_xyz':p2['palm_xyz'],
            'planning_time':p1['planning_time']+p2['planning_time'],
            'detour':p1['palm_xyz']}


# Keep ROS-specific imports below --prepare-world support so it can run in a
# clean Python shell, as long as project tools are installed for world building.
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from moveit_msgs.msg import (RobotState, Constraints, JointConstraint,
                             PlanningScene, PlanningSceneComponents,
                             CollisionObject, AttachedCollisionObject)
from moveit_msgs.srv import (GetPositionIK, GetMotionPlan, GetStateValidity,
                             GetPlanningScene, ApplyPlanningScene)
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
try:
    from control_msgs.msg import JointTrajectoryControllerState
except ImportError:  # older control_msgs: tracking error simply not recorded
    JointTrajectoryControllerState = None


class GazeboPoseClient:
    """Sets static box poses in Gazebo for the kinematic virtual grasp.

    v1 spawned one blocking `gz service` CLI process per box every 0.12 s;
    each spawn costs ~0.1-0.3 s, blocked the control loop and loaded the CPU
    (visible as 'Service call timed out' warnings and a lower real-time
    factor).  v2 uses, in order of preference:
      1. the in-process gz-transport Python API (gz.transport13 / gz.msgs10),
      2. ONE non-blocking CLI call per cycle using set_pose_vector (all boxes).
    Blocking set() is used for grasp/release; update_async() while moving.
    """

    def __init__(self, service, has_vector):
        self.service = service
        self.vector_service = service + '_vector'
        self.has_vector = has_vector
        self.proc = None
        self.mode = 'cli'
        self.failures = 0
        try:
            from gz.transport13 import Node as GzNode
            from gz.msgs10.pose_pb2 import Pose as GzPose
            from gz.msgs10.pose_v_pb2 import Pose_V as GzPoseV
            from gz.msgs10.boolean_pb2 import Boolean as GzBool
            self._gz = (GzNode(), GzPose, GzPoseV, GzBool)
            self.mode = 'python'
        except Exception:
            self._gz = None

    def _fill(self, msg, name, xyz, quat):
        msg.name = name
        msg.position.x, msg.position.y, msg.position.z = [float(v) for v in xyz]
        (msg.orientation.x, msg.orientation.y,
         msg.orientation.z, msg.orientation.w) = [float(v) for v in quat]

    def _python_request(self, entries, timeout_ms):
        node, GzPose, GzPoseV, GzBool = self._gz
        if self.has_vector and len(entries) > 1:
            req = GzPoseV()
            for e in entries:
                self._fill(req.pose.add(), *e)
            ok, rep = node.request(self.vector_service, req, GzPoseV, GzBool, timeout_ms)
            return bool(ok and rep.data)
        for e in entries:
            req = GzPose()
            self._fill(req, *e)
            ok, rep = node.request(self.service, req, GzPose, GzBool, timeout_ms)
            if not (ok and rep.data):
                return False
        return True

    def _cli_args(self, entries, timeout_ms):
        if self.has_vector and len(entries) > 1:
            return ['gz', 'service', '-s', self.vector_service, '--reqtype', 'gz.msgs.Pose_V',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', str(timeout_ms),
                    '--req', cu.gz_pose_vector_text(entries)]
        if len(entries) != 1:
            raise ValueError('CLI fallback without set_pose_vector takes one entry')
        return ['gz', 'service', '-s', self.service, '--reqtype', 'gz.msgs.Pose',
                '--reptype', 'gz.msgs.Boolean', '--timeout', str(timeout_ms),
                '--req', cu.gz_pose_text(*entries[0])]

    def set(self, entries, timeout_ms=2200):
        """Blocking update; raises RuntimeError if Gazebo does not confirm."""
        if self.mode == 'python':
            try:
                if self._python_request(entries, timeout_ms):
                    return
            except Exception as exc:  # API mismatch -> permanent CLI fallback
                print(f'[WARN] gz-transport Python API unusable ({exc}); using gz CLI')
                self.mode = 'cli'
            else:
                raise RuntimeError(f'Gazebo pose update rejected for {[e[0] for e in entries]}')
        groups = [entries] if (self.has_vector and len(entries) > 1) else [[e] for e in entries]
        for g in groups:
            proc = subprocess.run(self._cli_args(g, timeout_ms), capture_output=True, text=True,
                                  timeout=timeout_ms / 1000. + 2)
            if proc.returncode or 'data: true' not in proc.stdout:
                raise RuntimeError(f'Gazebo pose update rejected for {[e[0] for e in g]}: '
                                   + (proc.stderr or proc.stdout)[-280:])

    def update_async(self, entries):
        """Non-blocking follower update.  Returns False if the PREVIOUS
        asynchronous update failed (counted by the caller), else True."""
        if self.mode == 'python':
            try:
                return self._python_request(entries, 300)
            except Exception as exc:
                print(f'[WARN] gz-transport Python API unusable ({exc}); using gz CLI')
                self.mode = 'cli'
        ok = True
        if self.proc is not None:
            if self.proc.poll() is None:
                return True                      # previous update still running: skip a cycle
            out = self.proc.stdout.read() if self.proc.stdout else ''
            ok = self.proc.returncode == 0 and 'data: true' in out
            self.proc = None
        if self.has_vector or len(entries) == 1:
            self.proc = subprocess.Popen(self._cli_args(entries, 800), stdout=subprocess.PIPE,
                                         stderr=subprocess.DEVNULL, text=True)
        else:
            self.set(entries, 800)
        return ok


class DualExchange(Node):
    def __init__(self,args):
        super().__init__('dual_robot_shared_pick_place')
        self.args=args
        self.current=None
        self.feedback_t=0.
        self.create_subscription(JointState,'/joint_states',self._joint_cb,10)
        self.tf=Buffer()
        self.tf_listener=TransformListener(self.tf,self)
        self.ik=self.create_client(GetPositionIK,'/compute_ik')
        self.plan_client=self.create_client(GetMotionPlan,'/plan_kinematic_path')
        self.valid_client=self.create_client(GetStateValidity,'/check_state_validity')
        self.get_scene=self.create_client(GetPlanningScene,'/get_planning_scene')
        self.apply_scene=self.create_client(ApplyPlanningScene,'/apply_planning_scene')
        self.actions={r:ActionClient(self,FollowJointTrajectory,
            f'/{r}/joint_trajectory_controller/follow_joint_trajectory') for r in ROBOTS}
        self.orient={}
        self.attached=set()
        self.following=set()
        self.relative={}
        self.stages=[]
        self.coordination=[]
        self.current_stage='startup'
        # v2: planning/timing profile, diagnostics, timing measurement
        self.legacy=bool(getattr(args,'legacy_planning',False))
        self.profile=self._make_profile(args)
        self.rng=random.Random(getattr(args,'seed',2026))
        self.limits=cu.load_joint_limits(URDF,ALL_JOINTS)
        self.plan_log=[]
        self.last_failure=None
        self.scene_version=0
        self.sim_time=None
        self.track_err={r:0. for r in ROBOTS}
        self.gz=None
        self.create_subscription(Clock,'/clock',self._clock_cb,qos_profile_sensor_data)
        if JointTrajectoryControllerState is not None:
            for r in ROBOTS:
                self.create_subscription(JointTrajectoryControllerState,
                    f'/{r}/joint_trajectory_controller/controller_state',
                    lambda m,r=r:self._ctrl_cb(r,m),qos_profile_sensor_data)

    def _make_profile(self,args):
        prof=dict(LEGACY_PROFILE if self.legacy else PROFILE_DEFAULTS)
        if not self.legacy:
            for k in ('vel_scale','acc_scale','carry_vel_scale','carry_acc_scale','ik_seeds','plan_retries'):
                if getattr(args,k,None) is not None:prof[k]=getattr(args,k)
        return prof

    def set_legacy(self,legacy):
        """Switch profile at runtime (used by the benchmark in the repair demo)."""
        self.legacy=bool(legacy)
        self.profile=self._make_profile(self.args)

    def _clock_cb(self,msg):
        self.sim_time=msg.clock.sec+msg.clock.nanosec*1e-9

    def _ctrl_cb(self,r,msg):
        try:
            e=max((abs(x) for x in msg.error.positions),default=0.)
        except AttributeError:
            return
        if math.isfinite(e):self.track_err[r]=max(self.track_err[r],e)

    def _log_plan(self,**entry):
        entry['wall_time']=time.time()
        entry['profile']='legacy' if self.legacy else 'v2'
        entry['benchmark']=bool(getattr(self,'in_benchmark',False))
        self.plan_log.append(entry)
        return entry

    def _joint_cb(self,msg):
        if len(msg.name)!=len(msg.position) or len(set(msg.name))!=len(msg.name): return
        s=dict(zip(msg.name,msg.position))
        if all(n in s and math.isfinite(s[n]) for n in ALL_JOINTS):
            self.current=s
            self.feedback_t=time.monotonic()

    def spin_until(self,predicate,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.025)
            if predicate(): return True
        return predicate()

    def call(self,cli,req,timeout=25):
        f=cli.call_async(req)
        if not self.spin_until(f.done,timeout) or f.result() is None:
            raise RuntimeError(f'ROS service failed/timed out: {cli.srv_name}')
        return f.result()

    def fresh(self):
        if self.current is None or time.monotonic()-self.feedback_t>1.6:
            raise RuntimeError('Missing/stale 12-joint state feedback')

    def tf_pose(self,frame):
        for _ in range(75):
            try:
                tr=self.tf.lookup_transform('world',frame,Time())
                t,q=tr.transform.translation,tr.transform.rotation
                return ((t.x,t.y,t.z),(q.x,q.y,q.z,q.w))
            except Exception:
                rclpy.spin_once(self,timeout_sec=.05)
        raise RuntimeError(f'Missing world->{frame} TF')

    @staticmethod
    def robot_state(state,diff=False):
        msg=RobotState()
        msg.is_diff=diff
        msg.joint_state.name=ALL_JOINTS
        msg.joint_state.position=[float(state[n]) for n in ALL_JOINTS]
        return msg

    def valid(self,state):
        req=GetStateValidity.Request()
        req.group_name='both_arms'
        req.robot_state=self.robot_state(state,diff=bool(self.attached))
        return self.call(self.valid_client,req,12).valid

    def scene(self):
        req=GetPlanningScene.Request()
        # Ask for geometry, not just WORLD_OBJECT_NAMES: the latter returned
        # an intermittent empty scene on an earlier MoveIt startup.
        req.components.components=(PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                   PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        return self.call(self.get_scene,req,12).scene

    def assert_scene(self):
        for k in range(4):
            s=self.scene()
            world_ids={c.id for c in s.world.collision_objects}
            attached={c.object.id:c.link_name for c in s.robot_state.attached_collision_objects}
            if len(world_ids)+len(attached)>=14 and all(
                (BOX[r]['id'] in attached and attached[BOX[r]['id']]==BOX[r]['palm'])
                if r in self.attached else
                (BOX[r]['id'] in world_ids and BOX[r]['id'] not in attached)
                for r in ROBOTS):
                return
            self.spin_until(lambda:False,.2)
        raise RuntimeError(f'MoveIt planning scene inconsistent: world={len(world_ids)}, attached={attached}')

    def startup(self):
        if os.environ.get('ROS_DOMAIN_ID')!='47':
            raise RuntimeError('Set ROS_DOMAIN_ID=47 (simulation only)')
        if not WORLD_SDF.is_file():
            raise RuntimeError('Generated Gazebo world is missing')
        import xml.etree.ElementTree as ET
        world=ET.parse(WORLD_SDF).getroot()
        for r in ROBOTS:
            box=world.find(f".//world/model[@name='{BOX[r]['model']}']")
            if box is None or (box.findtext('static') or '').strip()!='true':
                raise RuntimeError(f'{BOX[r]["model"]} must be STATIC in Gazebo. Run --prepare-world with simulator stopped.')
        cmd=subprocess.run(['gz','service','-l'],capture_output=True,text=True,timeout=10)
        if cmd.returncode or WORLD_SERVICE not in cmd.stdout.splitlines():
            raise RuntimeError('Gazebo collaborative_pick_place world unavailable')
        self.gz=GazeboPoseClient(WORLD_SERVICE,(WORLD_SERVICE+'_vector') in cmd.stdout.splitlines())
        print(f'[STARTUP] Gazebo pose updates via {self.gz.mode}'
              f'{" + set_pose_vector" if self.gz.has_vector else ""}; '
              f'profile={"LEGACY v1" if self.legacy else "v2"} {self.profile}')
        ps=subprocess.run(['ps','-eo','args'],capture_output=True,text=True,timeout=5)
        count=sum('/moveit_ros_move_group/move_group' in line and '--ros-args' in line
                  for line in ps.stdout.splitlines())
        if count > 1:
            raise RuntimeError(
                f'Multiple MoveIt processes detected: {count}'
            )
        if count == 0:
            print('[STARTUP] Checking MoveIt services directly')
        for cli in (self.ik,self.plan_client,self.valid_client,self.get_scene,self.apply_scene):
            if not cli.wait_for_service(timeout_sec=10):
                raise RuntimeError(f'Missing MoveIt service {cli.srv_name}')
        for r in ROBOTS:
            if not self.actions[r].wait_for_server(timeout_sec=10):
                raise RuntimeError(f'{r} trajectory controller action unavailable')
        if not self.spin_until(lambda:self.current is not None,12):
            raise RuntimeError('Combined joint states unavailable')
        self.fresh()
        # Require a fresh, home-position cell; do not replay saved plans from a
        # partially completed pick/place run. Restart fresh simulation first.
        for r in ROBOTS:
            maxhome=max(abs(self.current[n]-v) for n,v in zip(JOINTS[r],HOME_JOINTS))
            if maxhome>.10:
                raise RuntimeError(f'{r} is not at task home (error {maxhome:.3f}rad). Restart a fresh scene; no motion commanded.')
            base, _=self.tf_pose(f'{r}_base_link')
            if math.dist(base,BOX[r]['base'])>.02:
                raise RuntimeError(f'{r} TF base mismatch: {base}')
            _,self.orient[r]=self.tf_pose(BOX[r]['palm'])
        # One-time recovery of empty scene only before any movement and only at
        # fresh home; never reimport during an active grasp.
        try:
            self.assert_scene()
        except RuntimeError:
            s=self.scene()
            if s.world.collision_objects or s.robot_state.attached_collision_objects:
                raise
            print('[SCENE] Empty MoveIt scene at home: importing original geometry once.')
            importer=SCRIPTS/'import_gazebo_scene.py'
            p=subprocess.run([sys.executable,str(importer)],cwd=ROOT,
                             capture_output=True,text=True,timeout=45)
            if p.returncode:
                raise RuntimeError('Scene importer failed: '+p.stdout[-600:]+p.stderr[-600:])
            self.assert_scene()
            self.scene_version+=1
        if not self.valid(dict(self.current)):
            raise RuntimeError('Initial 12-joint state invalid in MoveIt')
        print('[READY] UR5 + UR7e, KDL IK, MoveIt scene, controllers, static blocks verified.')
        print('Simulation-only, fixed-open fingers, kinematic virtual grasp.')

    def _ik_request(self,r,xyz,seed_state,avoid,timeout_s):
        req=GetPositionIK.Request()
        ik=req.ik_request
        ik.group_name=r+'_arm'
        ik.ik_link_name=BOX[r]['palm']
        ik.robot_state=self.robot_state(seed_state,diff=bool(self.attached))
        ik.avoid_collisions=bool(avoid)
        ik.timeout.sec=int(timeout_s)
        ik.timeout.nanosec=int(round((timeout_s-int(timeout_s))*1e9))
        goal=PoseStamped()
        goal.header.frame_id='world'
        goal.pose=pose(xyz,self.orient[r])
        ik.pose_stamped=goal
        res=self.call(self.ik,req,max(12,timeout_s+8))
        if res.error_code.val!=1:return None
        sol=dict(zip(res.solution.joint_state.name,res.solution.joint_state.position))
        if not all(n in sol and math.isfinite(sol[n]) for n in JOINTS[r]):return None
        return {n:sol[n] for n in JOINTS[r]}

    def ik_solutions(self,r,xyz,start):
        """Collision-free IK solutions for r, closest to start first.

        v1 asked KDL once, seeded at the current state.  Near the stretched-arm
        boundary KDL then lands in arbitrary branches (e.g. UR7e shoulder +pi,
        elbow flipped, wrists +-2pi), producing 8+ rad joint goals that
        RRTConnect must reach through the shared workspace.  v2 seeds several
        times, maps every joint to its 2*pi equivalent nearest the start (same
        pose), validates each candidate in the CURRENT planning scene (incl.
        attached boxes) and ranks by joint-space distance.
        Returns (solutions, failure_class)."""
        names=JOINTS[r]
        if self.legacy:
            out=self._ik_request(r,xyz,start,True,self.profile['ik_timeout'])
            if out is None:return [],cu.NO_IK
            comb=dict(start);comb.update(out)
            return ([out],None) if self.valid(comb) else ([],cu.IK_IN_COLLISION)
        seeds=cu.seed_states(start,names,HOME_JOINTS,self.limits,self.profile['ik_seeds'],self.rng)
        found=[];in_collision=0;reachable=False
        for k,seed_q in enumerate(seeds):
            seed_full=dict(start);seed_full.update(seed_q)
            out=self._ik_request(r,xyz,seed_full,True,self.profile['ik_timeout'])
            if out is None:
                if k==1 and not found and not reachable:
                    # Two collision-aware attempts failed: is the pose reachable at all?
                    if self._ik_request(r,xyz,start,False,self.profile['ik_timeout']) is None:
                        return [],cu.NO_IK
                    reachable=True
                continue
            reachable=True
            out=cu.normalize_solution(out,start,self.limits)
            comb=dict(start);comb.update(out)
            if self.valid(comb):found.append(out)
            else:in_collision+=1
        if not found:
            return [],(cu.IK_IN_COLLISION if reachable or in_collision else cu.NO_IK)
        return cu.rank_ik_solutions(found,start,names),None

    def solve_ik(self,r,xyz,start):
        """Backward-compatible: best collision-free goal or None."""
        sols,_=self.ik_solutions(r,xyz,start)
        return sols[0] if sols else None

    def _scales(self,r):
        carrying=(r in self.attached) or (r in self.following)
        if carrying:return self.profile['carry_vel_scale'],self.profile['carry_acc_scale']
        return self.profile['vel_scale'],self.profile['acc_scale']

    def _motion_request(self,r,goal,start,time_budget):
        req=GetMotionPlan.Request()
        m=req.motion_plan_request
        m.group_name=r+'_arm'
        m.planner_id='RRTConnectkConfigDefault'
        m.allowed_planning_time=float(time_budget)
        m.num_planning_attempts=3
        vel,acc=self._scales(r)
        m.max_velocity_scaling_factor=float(vel)
        m.max_acceleration_scaling_factor=float(acc)
        m.start_state=self.robot_state(start,diff=bool(self.attached))
        c=Constraints()
        for n,x in goal.items():
            j=JointConstraint()
            j.joint_name=n
            j.position=float(x)
            j.tolerance_above=j.tolerance_below=.001
            j.weight=1.
            c.joint_constraints.append(j)
        m.goal_constraints=[c]
        return req

    def plan(self,r,xyz,start,label,check=False):
        """IK + RRTConnect with bounded, classified retries.

        Returns the plan dict (unchanged format) or None; self.last_failure
        holds the failure class.  With check=True the dense local path check
        is part of the attempt, so a validation failure is retried too."""
        t0=time.monotonic()
        self.last_failure=None
        sols,ik_fail=self.ik_solutions(r,xyz,start)
        ik_s=time.monotonic()-t0
        if not sols:
            self.last_failure=ik_fail
            print(f'  {label}: {ik_fail.replace("_"," ")} {tuple(round(x,3) for x in xyz)}')
            self._log_plan(robot=r,label=label,target_xyz=list(xyz),start=[start[n] for n in JOINTS[r]],
                           success=False,failure=ik_fail,ik_time_s=ik_s,attempts=[])
            return None
        budgets=(9.,) if self.legacy else (5.,10.,15.)
        schedule=cu.retry_schedule(self.profile['plan_retries'],len(sols),budgets)
        attempts=[]
        for k,(sol_idx,budget) in enumerate(schedule):
            goal=sols[min(sol_idx,len(sols)-1)]
            a0=time.monotonic()
            try:
                response=self.call(self.plan_client,self._motion_request(r,goal,start,budget),budget*2+15).motion_plan_response
            except RuntimeError as exc:
                attempts.append({'budget_s':budget,'ik_branch':sol_idx,'failure':cu.SERVICE,'detail':str(exc)[:160]})
                self.last_failure=cu.SERVICE
                break
            code=int(response.error_code.val)
            fail=cu.classify_moveit_code(code)
            entry={'budget_s':budget,'ik_branch':sol_idx,'moveit_code':code,
                   'moveit_code_name':cu.MOVEIT_CODE_NAMES.get(code,'?'),
                   'goal_distance_l2':cu.joint_l2(goal,start,JOINTS[r]),
                   'call_s':time.monotonic()-a0,
                   'moveit_planning_time_s':float(response.planning_time)}
            if fail is None:
                p=self._to_plan(r,label,response,start,goal,xyz)
                if check:
                    try:
                        entry['sampled_states']=self.path_check(p,start)
                    except RuntimeError as exc:
                        fail=cu.VALIDATION;entry['detail']=str(exc)[:160]
                if fail is None:
                    attempts.append(entry)
                    m=cu.trajectory_metrics(p,self.args.scale)
                    self._log_plan(robot=r,label=label,target_xyz=list(xyz),
                                   start=[start[n] for n in JOINTS[r]],goal=[goal[n] for n in JOINTS[r]],
                                   success=True,failure=None,ik_time_s=ik_s,ik_branches=len(sols),
                                   attempts=attempts,metrics=m,
                                   vel_acc_scale=list(self._scales(r)),time_scale=self.args.scale)
                    if k>0:print(f'  {label}: succeeded on attempt {k+1}/{len(schedule)}')
                    return p
            entry['failure']=fail
            attempts.append(entry)
            self.last_failure=fail
            print(f'  {label}: attempt {k+1}/{len(schedule)} failed: {fail} (MoveIt {code} {entry["moveit_code_name"]})')
            if fail not in cu.RETRYABLE:break
        self._log_plan(robot=r,label=label,target_xyz=list(xyz),start=[start[n] for n in JOINTS[r]],
                       goal=[sols[0][n] for n in JOINTS[r]],success=False,failure=self.last_failure,
                       ik_time_s=ik_s,ik_branches=len(sols),attempts=attempts)
        if self.legacy:print(f'  {label}: RRTConnect failed ({attempts[-1].get("moveit_code","?")})')
        return None

    def plan_checked(self,r,xyz,start,label):
        """plan() + dense local path check, both inside the retry loop."""
        return self.plan(r,xyz,start,label,check=True)

    def _to_plan(self,r,label,response,start,goal,xyz):
        traj=response.trajectory.joint_trajectory
        if set(traj.joint_names)!=set(JOINTS[r]) or len(traj.points)<2:
            raise RuntimeError(f'{label}: invalid planned joint names/waypoints')
        points=[]
        prev=-1.
        for pt in traj.points:
            t=pt.time_from_start.sec+pt.time_from_start.nanosec*1e-9
            if t<=prev or not math.isfinite(t) or len(pt.positions)!=6:
                raise RuntimeError(f'{label}: invalid waypoint time/shape')
            if not all(math.isfinite(v) for v in pt.positions):
                raise RuntimeError(f'{label}: invalid joint values')
            points.append({'time':t,'positions':list(map(float,pt.positions))})
            prev=t
        if points[-1]['time']<=0:raise RuntimeError('Zero-duration trajectory')
        return {'robot':r,'label':label,'joint_names':list(traj.joint_names),
                'start':[start[n] for n in traj.joint_names],
                'goal':[goal[n] for n in traj.joint_names],
                'points':points,'palm_xyz':list(xyz),'planning_time':float(response.planning_time)}

    def path_check(self,plan,start,dt=.07):
        count=0
        pts=plan['points']
        if max(abs(start[n]-v) for n,v in zip(plan['joint_names'],plan['start']))>.02:
            raise RuntimeError('Planned start does not match requested initial state')
        for a,b in zip(pts[:-1],pts[1:]):
            max_dq=max(abs(x-y) for x,y in zip(a['positions'],b['positions']))
            segments=max(1,math.ceil((b['time']-a['time'])/dt),math.ceil(max_dq/.015))
            for j in range(segments+1):
                alpha=j/segments
                state=dict(start)
                state.update({n:x+alpha*(y-x) for n,x,y in
                              zip(plan['joint_names'],a['positions'],b['positions'])})
                if not self.valid(state):
                    raise RuntimeError(f'{plan["label"]}: collision at sampled segment point {count}')
                count+=1
        print(f'  {plan["label"]}: {len(pts)} RRT waypoints; {count} valid state samples')
        # Remember WHAT this plan was validated against (scene + full 12-joint
        # start) so move_one() can skip an identical re-check (v2).
        plan['validated']={'scene_version':self.scene_version,
                           'attached':sorted(self.attached),
                           'start':[float(start[n]) for n in ALL_JOINTS]}
        return count

    def single_goal(self,plan,delay=0.):
        goal=FollowJointTrajectory.Goal()
        goal.trajectory.joint_names=list(plan['joint_names'])
        def add(t,positions):
            ns=round(t*1e9)
            pt=JointTrajectoryPoint()
            pt.positions=[float(v) for v in positions]
            pt.time_from_start.sec=ns//1_000_000_000
            pt.time_from_start.nanosec=ns%1_000_000_000
            goal.trajectory.points.append(pt)
        add(.05,plan['start'])
        if delay>.0:add(delay+.05,plan['start'])
        for pt in plan['points']:
            add(delay+.10+max(0.,pt['time']-plan['points'][0]['time'])*self.args.scale,
                pt['positions'])
        return goal

    def _gazebo_set_box(self,r,xyz,quat=(0.,0.,0.,1.)):
        if self.gz is None:
            self.gz=GazeboPoseClient(WORLD_SERVICE,False)
        self.gz.set([(BOX[r]['model'],xyz,quat)])

    def grasp(self,r):
        palm,q=self.tf_pose(BOX[r]['palm'])
        home=BOX[r]['home']
        delta=tuple(x-y for x,y in zip(home,palm))
        self.relative[r]=(rot(quat_inv(q),delta),quat_inv(q))
        self.following.add(r)
        self.follow_once(r)
        print(f'[GRASP] {r} virtual grasp {BOX[r]["model"]}, palm-offset {tuple(round(x,3) for x in self.relative[r][0])}')

    def _box_pose(self,r):
        palm,q=self.tf_pose(BOX[r]['palm'])
        rel,relq=self.relative[r]
        offset=rot(q,rel)
        return tuple(x+y for x,y in zip(palm,offset)),quat_mul(q,relq)

    def follow_once(self,r):
        xyz,quat=self._box_pose(r)
        self._gazebo_set_box(r,xyz,quat)

    def update_followers(self):
        """One non-blocking update for ALL carried boxes (v2)."""
        if not self.following:return
        entries=[(BOX[r]['model'],*self._box_pose(r)) for r in sorted(self.following)]
        if self.legacy:
            for e in entries:self.gz.set([e])
            return
        if not self.gz.update_async(entries):
            raise RuntimeError(f'Gazebo pose update rejected for {[e[0] for e in entries]}')

    def _sim_now(self):
        return self.sim_time

    def _timing(self,label,planned,wall0,sim0,robots):
        wall=time.monotonic()-wall0
        sim1=self.sim_time
        sim=(sim1-sim0) if (sim0 is not None and sim1 is not None) else None
        rtf=(sim/wall) if (sim is not None and wall>0) else None
        rec={'planned_s':planned,'wall_s':wall,'sim_s':sim,'real_time_factor':rtf,
             'max_tracking_error_rad':{r:self.track_err[r] for r in robots}}
        extra=f', sim {sim:.1f}s, RTF {rtf:.2f}' if rtf is not None else ''
        print(f'[TIME] {label}: planned {planned:.1f}s, wall {wall:.1f}s{extra}')
        return rec

    def move_one(self,plan,follow=True):
        r=plan['robot'];label=plan['label']
        self.current_stage=label
        self.fresh(); self.assert_scene()
        initial=dict(self.current)
        if max(abs(initial[n]-v) for n,v in zip(plan['joint_names'],plan['start']))>.015:
            raise RuntimeError(f'{label}: live state changed since planning')
        if not self.valid(initial):raise RuntimeError(f'{label}: combined state collision-invalid')
        v=plan.get('validated')
        if (self.profile['reuse_validated_plans'] and v and v['scene_version']==self.scene_version
                and v['attached']==sorted(self.attached)
                and max(abs(initial[n]-x) for n,x in zip(ALL_JOINTS,v['start']))<.002):
            print(f'  {label}: reusing dense check from planning (same scene, same 12-joint start)')
        else:
            self.path_check(plan,initial)
        # v2.1 SIMULATION ONLY: smooth abrupt RRT waypoint corners with
        # shape-preserving dense cubic samples, then revalidate the CHANGED
        # geometric path against the current 12-joint MoveIt scene.
        # Never execute a smoothed path that was not collision-checked.
        try:
            smooth=cu.smooth_joint_plan(plan)
            self.path_check(smooth,initial)
            plan=smooth
            print(f'  [SMOOTH] {label}: {smooth["smoothing"]["original_waypoints"]} -> '
                  f'{len(smooth["points"])} controller samples; live collision check PASS')
        except (ValueError,RuntimeError) as exc:
            print(f'  [SMOOTH] {label}: smoothing rejected ({exc}); using previously validated original')
        goal=self.single_goal(plan)
        duration=goal.trajectory.points[-1].time_from_start.sec+goal.trajectory.points[-1].time_from_start.nanosec*1e-9
        action=self.actions[r]
        fut=action.send_goal_async(goal)
        if not self.spin_until(fut.done,8):raise RuntimeError(f'{label}: controller did not accept goal')
        handle=fut.result()
        if handle is None or not handle.accepted:raise RuntimeError(f'{label}: controller rejected goal')
        result=handle.get_result_async()
        print(f'[EXEC] {label}: {duration:.1f}s')
        wall0=time.monotonic();sim0=self.sim_time;self.track_err[r]=0.
        deadline=time.monotonic()+duration/0.3+25   # tolerate Gazebo running at >=30 % real time
        next_follow=time.monotonic()
        misses=0
        while not result.done() and time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.025)
            if follow and self.following and time.monotonic()>=next_follow:
                try:self.update_followers();misses=0
                except Exception as exc:
                    misses+=1
                    print('[WARN] virtual follower:',exc)
                    if misses>=3:
                        handle.cancel_goal_async()
                        raise RuntimeError('Lost Gazebo follower; cancelled trajectory (not safety rated)')
                next_follow=time.monotonic()+self.profile['follow_period']
        if not result.done():
            handle.cancel_goal_async()
            raise RuntimeError(f'{label}: controller timed out')
        timing=self._timing(label,duration,wall0,sim0,[r])
        answer=result.result()
        if (answer is None or answer.status!=GoalStatus.STATUS_SUCCEEDED
                or answer.result.error_code!=0):
            raise RuntimeError(f'{label}: controller failed {answer}')
        self.spin_until(lambda:False,.22)
        self.fresh()
        error=max(abs(self.current[n]-x) for n,x in zip(plan['joint_names'],plan['goal']))
        if error>.03:raise RuntimeError(f'{label}: final joint error {error:.4f} rad')
        xyz,_=self.tf_pose(BOX[r]['palm'])
        distance=math.dist(xyz,plan['palm_xyz'])
        if distance>.035:raise RuntimeError(f'{label}: palm error {distance:.4f} m')
        if r in self.following:self.follow_once(r)
        print(f'[PASS] {label}: joint error={error:.4f}rad, palm error={distance:.4f}m')
        self.stages.append({'stage':label,'robot':r,'duration_s':duration,
                            'joint_error_rad':error,'palm_error_m':distance,
                            'timing':timing,'metrics':cu.trajectory_metrics(plan,self.args.scale)})

    def plan_one(self,r,xyz,label):
        self.current_stage=f'planning {label}'
        self.fresh()
        start=dict(self.current)
        p=self.plan_checked(r,xyz,start,label)
        if p is None:raise RuntimeError(f'No valid plan for {label} ({self.last_failure}); no movement at this stage')
        return p

    def _box_scene(self,r):
        s=self.scene()
        bid=BOX[r]['id']
        world={o.id for o in s.world.collision_objects}
        attached=[a for a in s.robot_state.attached_collision_objects if a.object.id==bid]
        return world, attached

    def attach_moveit(self,r):
        world,attached=self._box_scene(r)
        bid=BOX[r]['id'];palm=BOX[r]['palm']
        if attached:
            if len(attached)!=1 or attached[0].link_name!=palm or bid in world:
                raise RuntimeError(f'{r}: preexisting attachment invalid')
            self.attached.add(r)
            self.assert_scene();return
        if bid not in world:raise RuntimeError(f'{r}: box missing from MoveIt scene')
        rel,relq=self.relative[r]
        diff=PlanningScene();diff.is_diff=True;diff.robot_state.is_diff=True
        remove=CollisionObject();remove.id=bid;remove.header.frame_id='world';remove.operation=CollisionObject.REMOVE
        diff.world.collision_objects.append(remove)
        item=AttachedCollisionObject()
        item.link_name=palm
        item.touch_links=[palm,f'{r}_gripper_finger_left',f'{r}_gripper_finger_right']
        item.object.id=bid;item.object.header.frame_id=palm;item.object.operation=CollisionObject.ADD
        primitive=SolidPrimitive();primitive.type=SolidPrimitive.BOX;primitive.dimensions=[EDGE]*3
        item.object.primitives.append(primitive)
        item.object.primitive_poses.append(pose(rel,relq))
        diff.robot_state.attached_collision_objects.append(item)
        req=ApplyPlanningScene.Request();req.scene=diff
        reply=self.call(self.apply_scene,req,12)
        for _ in range(6):
            world2,att2=self._box_scene(r)
            if len(att2)==1 and att2[0].link_name==palm and bid not in world2:
                if not reply.success:print('[WARN] MoveIt service reported false but attached scene readback passed')
                self.attached.add(r)
                self.scene_version+=1
                self.assert_scene()
                if not self.valid(dict(self.current)):
                    raise RuntimeError(f'{r}: attached start state collision-invalid')
                print(f'[PASS] {r} {bid} attached in MoveIt')
                return
            self.spin_until(lambda:False,.25)
        raise RuntimeError(f'{r}: MoveIt attachment NOT verified; do not repeat full run')

    def release_moveit(self,r):
        bid=BOX[r]['id'];palm=BOX[r]['palm']
        diff=PlanningScene();diff.is_diff=True;diff.robot_state.is_diff=True
        attached=AttachedCollisionObject();attached.link_name=palm
        attached.object.id=bid;attached.object.operation=CollisionObject.REMOVE
        diff.robot_state.attached_collision_objects.append(attached)
        obj=CollisionObject();obj.id=bid;obj.header.frame_id='world';obj.operation=CollisionObject.ADD
        primitive=SolidPrimitive();primitive.type=SolidPrimitive.BOX;primitive.dimensions=[EDGE]*3
        obj.primitives.append(primitive)
        obj.primitive_poses.append(pose(BOX[r]['dest']))
        diff.world.collision_objects.append(obj)
        req=ApplyPlanningScene.Request();req.scene=diff
        reply=self.call(self.apply_scene,req,12)
        for _ in range(6):
            world,att=self._box_scene(r)
            if bid in world and not att:
                if not reply.success:print('[WARN] release service response false, scene readback passed')
                self.attached.remove(r)
                self.scene_version+=1
                self.assert_scene()
                print(f'[PASS] {r} released box into MoveIt world')
                return
            self.spin_until(lambda:False,.25)
        raise RuntimeError(f'{r}: MoveIt release NOT verified')

    def pickup(self,r):
        b=BOX[r];x,y,_=b['home']
        self.move_one(self.plan_one(r,(x,y,1.02),f'{r}_approach'))
        chosen=None
        for z in (.90,.92,.94,.96):
            p=self.plan_checked(r,(x,y,z),dict(self.current),f'{r}_pregrasp')
            if p:
                chosen=(z,p);break
        if chosen is None:raise RuntimeError(f'{r}: no valid pregrasp')
        z,p=chosen
        self.move_one(p)
        self.grasp(r)
        # Mirrors already-tested UR5 handling: the initial 7cm lift happens
        # before attachment in MoveIt. This stage is only sampled against the
        # block's original world position; carried volume is not attached yet.
        self.move_one(self.plan_one(r,(x,y,z+.07),f'{r}_initial_lift'))
        self.attach_moveit(r)
        self.move_one(self.plan_one(r,(x,y,1.07),f'{r}_lift_clear'))
        return z

    def check_pair(self,plans,delays,dt=.05,skew=.15,stop_early=False):
        """Combined state collision validation including launch-offset uncertainty.

        A requested controller delay is represented by an initial hold. The
        validator checks additional +/-skew on UR7e's relative launch time.
        """
        # v2: the step is also bounded by joint displacement (profile
        # check_max_dq), so faster trajectories are NOT checked more coarsely.
        max_t,steps=cu.combined_sample_count(plans,delays,self.args.scale,dt,
                                             self.profile['check_max_dq'],skew)
        stats={'checked':0,'invalid':0,'first_conflict_time_s':None,'time_step_s':max_t/steps}
        for start_skew in (-skew,0.,skew):
            for i in range(steps+1):
                t=i*max_t/steps
                combined={}
                for r in ROBOTS:
                    shift=(start_skew if r=='ur7e' else 0.)
                    u=max(0.,(t-delays[r]-shift)/self.args.scale)
                    combined.update(path_interp(plans[r],u))
                stats['checked']+=1
                if not self.valid(combined):
                    stats['invalid']+=1
                    if stats['first_conflict_time_s'] is None:
                        stats['first_conflict_time_s']=round(t,3)
                    if stop_early:return stats
        return stats

    def _detour_plan(self,r,via_xyz,final_xyz,start):
        first=self.plan_checked(r,via_xyz,start,f'{r}_via')
        if first is None:return None
        after=dict(start);after.update(dict(zip(first['joint_names'],first['goal'])))
        second=self.plan_checked(r,final_xyz,after,f'{r}_transfer_after_via')
        if second is None:return None
        return combine_paths(first,second)

    def coordinate(self,start):
        """Plan shared transfer pair then adapt schedule/route if it collides."""
        self.current_stage='shared_transfer_coordination'
        self.assert_scene();self.fresh()
        if self.attached!=set(ROBOTS):
            raise RuntimeError('Both boxes must be attached in MoveIt before shared transfer')
        destinations={r:(BOX[r]['dest'][0],BOX[r]['dest'][1],1.07) for r in ROBOTS}
        plans={}
        for r in ROBOTS:
            p=self.plan_checked(r,destinations[r],start,f'{r}_shared_transfer')
            if p is None:raise RuntimeError(f'{r}: cannot plan shared transfer ({self.last_failure})')
            plans[r]=p
        report={'task':'simultaneous_two_block_shared_workspace_transfer',
                'original':{},'selected':None,
                'sampling_is_discrete':True,'online_replanning':False}
        base=self.check_pair(plans,{'ur5':0.,'ur7e':0.},dt=.075,stop_early=False)
        report['original']=base
        print(f'[SHARED] Independent plans: {base["checked"]} combined samples, {base["invalid"]} invalid')
        if base['invalid']==0:
            fine=self.check_pair(plans,{'ur5':0.,'ur7e':0.},dt=.025,stop_early=True)
            if fine['invalid']==0:
                report['selected']={'method':'independent_pair_already_collision_free',
                                    'delays':{'ur5':0.,'ur7e':0.},
                                    'validation':self.check_pair(plans,{'ur5':0.,'ur7e':0.},dt=.025)}
                return plans, report
        print('[SHARED] Conflict detected: trying coordinated temporal repair.')
        # Earliest safe delay with either robot taking priority. Does not change
        # task-space endpoints; this is a reproducible offline repair baseline.
        for hold_r in ('ur7e','ur5'):
            for delay in [float(x) for x in range(1,self.args.delay_max+1)]:
                delays={r:(delay if r==hold_r else 0.) for r in ROBOTS}
                coarse=self.check_pair(plans,delays,dt=.085,stop_early=True)
                if coarse['invalid']:continue
                fine=self.check_pair(plans,delays,dt=.025,stop_early=True)
                if fine['invalid']:continue
                report['selected']={'method':'task_preserving_temporal_repair',
                    'delayed_robot':hold_r,'delay_seconds':delay,'delays':delays,
                    'validation':self.check_pair(plans,delays,dt=.025)}
                print(f'[SHARED] Temporal repair PASS: hold {hold_r} for {delay:.1f}s')
                return plans,report
        print('[SHARED] Timing alone did not resolve it; trying RRTConnect detours.')
        # Task-preserving waypoint detours (same end-effector destination).
        # Fail closed if no alternative passes combined collision checks.
        vias={
            'ur7e':((.30,-.28,1.14),(.30,.28,1.14),(.42,.05,1.18)),
            'ur5': ((-.30,-.28,1.14),(-.30,.28,1.14),(-.42,.05,1.18)),
        }
        for r in ('ur7e','ur5'):
            for via in vias[r]:
                try:
                    alt=self._detour_plan(r,via,destinations[r],start)
                except RuntimeError as err:
                    print(f'  {r} via {via} rejected: {err}')
                    continue
                if alt is None:continue
                trial=dict(plans);trial[r]=alt
                for hold_r,delay in [(None,0.)]+[(x,d) for x in ROBOTS for d in range(1,self.args.delay_max+1,2)]:
                    delays={x:(float(delay) if x==hold_r else 0.) for x in ROBOTS}
                    if self.check_pair(trial,delays,dt=.085,stop_early=True)['invalid']:continue
                    if self.check_pair(trial,delays,dt=.025,stop_early=True)['invalid']:continue
                    report['selected']={'method':'task_preserving_spatial_detour',
                        'modified_robot':r,'via_palm_xyz':list(via),
                        'delays':delays,'validation':self.check_pair(trial,delays,dt=.025)}
                    print(f'[SHARED] Detour repair PASS: {r} via {via}, hold={delays}')
                    return trial,report
        report['selected']={'method':'NO_SAFE_REPAIR_FOUND'}
        RESULTS.mkdir(parents=True,exist_ok=True)
        (RESULTS/'dual_shared_transfer_conflict_report.json').write_text(json.dumps(report,indent=2))
        raise RuntimeError('No sampled-safe coordinated transfer found. Both robots hold their blocks; no shared transfer executed.')

    def execute_pair(self,plans,report):
        self.current_stage='coordinated_dual_transfer'
        delays=report['selected']['delays']
        self.assert_scene();self.fresh()
        start=dict(self.current)
        for r in ROBOTS:
            error=max(abs(start[n]-v) for n,v in zip(plans[r]['joint_names'],plans[r]['start']))
            if error>.015:raise RuntimeError(f'{r}: state changed since dual planning ({error:.3f}rad)')
        verified=self.check_pair(plans,delays,dt=.025,skew=.15)
        if verified['invalid']:
            raise RuntimeError('Dual transfer is no longer collision-free at sampled combined states')
        # Joint smoothing changes the swept geometry. Revalidate the actual
        # post-smoothed two-robot time schedule, INCLUDING skew and both boxes.
        try:
            smoothed={r:cu.smooth_joint_plan(plans[r]) for r in ROBOTS}
            smooth_validation=self.check_pair(smoothed,delays,dt=.025,skew=.15)
            if smooth_validation['invalid']:
                print('[SMOOTH] coordinated smoothing would collide; keeping validated original paths')
            else:
                plans=smoothed
                report['execution_smoothing_validation']=smooth_validation
                print('[SMOOTH] coordinated transfer: dense resampling and combined collision check PASS')
        except (ValueError,RuntimeError) as exc:
            print(f'[SMOOTH] coordinated smoothing rejected ({exc}); keeping original paths')
        goals={r:self.single_goal(plans[r],delays[r]) for r in ROBOTS}
        send={r:self.actions[r].send_goal_async(goals[r]) for r in ROBOTS}
        if not self.spin_until(lambda:all(x.done() for x in send.values()),9):
            raise RuntimeError('Coordinated goal accept timeout; inspect both arms')
        handles={r:f.result() for r,f in send.items()}
        if not all(h is not None and h.accepted for h in handles.values()):
            for h in handles.values():
                if h and h.accepted:h.cancel_goal_async()
            raise RuntimeError('One dual-robot goal was rejected')
        futures={r:h.get_result_async() for r,h in handles.items()}
        duration=max(goals[r].trajectory.points[-1].time_from_start.sec+
                     goals[r].trajectory.points[-1].time_from_start.nanosec*1e-9 for r in ROBOTS)
        print(f'[EXEC] COORDINATED transfer: {duration:.1f}s, schedule {delays}')
        wall0=time.monotonic();sim0=self.sim_time
        for r in ROBOTS:self.track_err[r]=0.
        deadline=time.monotonic()+duration/0.3+25
        miss=0;next_follow=time.monotonic()
        while not all(f.done() for f in futures.values()) and time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.025)
            if time.monotonic()>=next_follow:
                try:self.update_followers();miss=0
                except Exception as exc:
                    miss+=1;print('[WARN] combined followers:',exc)
                    if miss>=3:
                        for h in handles.values():h.cancel_goal_async()
                        raise RuntimeError('Lost simulated block follow; cancelled both goals (not safety rated)')
                next_follow=time.monotonic()+self.profile['follow_period']
        if not all(f.done() for f in futures.values()):
            for h in handles.values():h.cancel_goal_async()
            raise RuntimeError('Coordinated controllers timed out')
        timing=self._timing('coordinated transfer',duration,wall0,sim0,ROBOTS)
        report['execution_timing']=timing
        for r in ROBOTS:
            res=futures[r].result()
            if res is None or res.status!=GoalStatus.STATUS_SUCCEEDED or res.result.error_code!=0:
                raise RuntimeError(f'{r} shared transfer controller failed: {res}')
        self.spin_until(lambda:False,.25)
        self.fresh()
        for r in ROBOTS:
            joint_err=max(abs(self.current[n]-v) for n,v in zip(plans[r]['joint_names'],plans[r]['goal']))
            palm,_=self.tf_pose(BOX[r]['palm'])
            pos_err=math.dist(palm,plans[r]['palm_xyz'])
            if joint_err>.03 or pos_err>.035:
                raise RuntimeError(f'{r} dual transfer endpoint incorrect: {joint_err:.4f}rad, {pos_err:.4f}m')
            self.follow_once(r)
            print(f'[PASS] {r} shared transfer: joint={joint_err:.4f}rad, palm={pos_err:.4f}m')
            self.stages.append({'stage':'shared_transfer','robot':r,
                                'joint_error_rad':joint_err,'palm_error_m':pos_err,
                                'timing':timing,'metrics':cu.trajectory_metrics(plans[r],self.args.scale)})

    def place_release(self,r,grasp_z):
        b=BOX[r];x,y,_=b['dest']
        self.move_one(self.plan_one(r,(x,y,grasp_z+.07),f'{r}_place_above'))
        print(f'[RELEASE] {r} {b["model"]} -> {b["dest"]}')
        self.following.remove(r)
        self._gazebo_set_box(r,b['dest'])
        self.release_moveit(r)
        self.move_one(self.plan_one(r,(x,y,1.07),f'{r}_retreat'))
        self._gazebo_set_box(r,b['dest'])

    def run_summary(self):
        """Aggregate numbers for one run (planning + execution)."""
        # planning requests of THIS run only (benchmark trials are reported separately)
        plans=[p for p in self.plan_log if not p.get('benchmark')]
        ok=[p for p in plans if p['success']]
        fails={}
        for p in plans:
            if not p['success']:fails[p['failure']]=fails.get(p['failure'],0)+1
        ik_fail=sum(1 for p in plans if p['failure'] in (cu.NO_IK,cu.IK_IN_COLLISION))
        rrt_fail=sum(1 for p in plans for a in p.get('attempts',[]) if a.get('failure') in (cu.PLANNER_SEARCH,cu.PLANNER_TIMEOUT))
        val_fail=sum(1 for p in plans for a in p.get('attempts',[]) if a.get('failure')==cu.VALIDATION)
        times=[sum(a.get('call_s',0.) for a in p.get('attempts',[]))+p.get('ik_time_s',0.) for p in plans]
        lengths=[p['metrics']['path_length_l2_rad'] for p in ok]
        exec_planned=sum(s.get('timing',{}).get('planned_s',0.) for s in self.stages if s['stage']!='shared_transfer')
        exec_wall=sum(s.get('timing',{}).get('wall_s',0.) for s in self.stages if s['stage']!='shared_transfer')
        rtfs=[s['timing']['real_time_factor'] for s in self.stages if s.get('timing',{}).get('real_time_factor')]
        track=[max(s['timing']['max_tracking_error_rad'].values()) for s in self.stages if s.get('timing')]
        return {'planning_requests':len(plans),'planning_success':len(ok),
                'planning_success_rate':(len(ok)/len(plans)) if plans else None,
                'failures_by_class':fails,'failed_ik_requests':ik_fail,
                'rrtconnect_failed_attempts':rrt_fail,'validation_failed_attempts':val_fail,
                'mean_planning_time_s':(sum(times)/len(times)) if times else None,
                'mean_path_length_l2_rad':(sum(lengths)/len(lengths)) if lengths else None,
                'single_stage_planned_s':exec_planned,'single_stage_wall_s':exec_wall,
                'mean_real_time_factor':(sum(rtfs)/len(rtfs)) if rtfs else None,
                'max_tracking_error_rad':max(track) if track else None}

    def save_run(self,kind,outcome):
        RUNS.mkdir(parents=True,exist_ok=True)
        stamp=datetime.now().strftime('%Y%m%d_%H%M%S')
        target=RUNS/f'{stamp}_{kind}.json'
        target.write_text(json.dumps({'kind':kind,'profile':'legacy' if self.legacy else 'v2',
            'profile_values':self.profile,'seed':getattr(self.args,'seed',None),
            'time_scale':self.args.scale,'summary':self.run_summary(),
            'outcome':outcome,'planning_log':self.plan_log},indent=2,default=str))
        print('Run record:',target)
        return target

    def dry_run(self):
        initial=dict(self.current)
        for r in ROBOTS:
            home=BOX[r]['home']
            approach=self.plan_checked(r,(home[0],home[1],1.02),initial,f'{r}_approach_preflight')
            if approach is None:raise RuntimeError(f'{r}: approach plan not found ({self.last_failure})')
            after=dict(initial);after.update(dict(zip(approach['joint_names'],approach['goal'])))
            feasible=False
            for h in (.90,.92,.94,.96):
                pre=self.plan_checked(r,(home[0],home[1],h),after,f'{r}_pregrasp_preflight')
                if pre is not None:
                    feasible=True;break
            if not feasible:raise RuntimeError(f'{r}: no sampled-safe pregrasp')
        print('DRY RUN PASS: both pickup approaches/pregrasp plans found. No motion commanded.')
        print('NOTE: dual transfer/placement require attached-block scene states and are planned during execution.')

    def run(self,execute):
        self.startup()
        print('Dual shared task: UR5 box_1 ->',BOX['ur5']['dest'],
              '; UR7e box_4 ->',BOX['ur7e']['dest'])
        if not execute:
            self.dry_run();return
        grasps={}
        for r in ROBOTS:
            grasps[r]=self.pickup(r)
        self.fresh()
        plans,report=self.coordinate(dict(self.current))
        RESULTS.mkdir(parents=True,exist_ok=True)
        (RESULTS/'dual_shared_transfer_conflict_report.json').write_text(json.dumps(report,indent=2))
        self.coordination.append(report)
        self.execute_pair(plans,report)
        for r in ROBOTS:
            self.place_release(r,grasps[r])
        outcome={'status':'SIMULATION_TWO_BLOCK_TRANSFER_COMPLETED',
                 'grasp':'static_kinematic_pose_follow_not_physical',
                 'coordination_method':report['selected']['method'],
                 'blocks':{r:{k:list(v) if isinstance(v,tuple) else v for k,v in BOX[r].items()}
                           for r in ROBOTS},
                 'stages':self.stages, 'shared_trajectory':report,
                 'limitations':['Simulation only; fixed-open fingers, kinematic virtual grasp.',
                 'Offline synchronized sampled collision checks only, no online guard.',
                 'Initial 7cm lift does not represent block as attached in MoveIt.',
                 'This is a two-block shared-workspace transfer, not a direct robot-to-robot handoff.']}
        target=RESULTS/'dual_block_exchange_report.json'
        target.write_text(json.dumps(outcome,indent=2))
        self.save_run('dual_pick_place',outcome)
        print('\nPASS: TWO-ROBOT coordinated simulated pick/place COMPLETE')
        print('Conflict method:',report['selected']['method'])
        print('Saved:',target)


def main():
    ap=argparse.ArgumentParser(description='UR5+UR7e two-block shared workspace with collision-aware temporal/spatial repair (simulation only)')
    ap.add_argument('--prepare-world',action='store_true',help='Once, while simulator stopped: make box_4 static; does not change robots')
    ap.add_argument('--execute',action='store_true')
    ap.add_argument('--ack',default='',help='Required for simulated execution: SIMULATION_ONLY')
    add_common_args(ap,default_scale=1.)
    ap.add_argument('--delay-max',type=int,default=12,help='Max coordinated start delay seconds [2,30]')
    args=ap.parse_args()
    if args.prepare_world:
        if args.execute:ap.error('--prepare-world cannot be combined with --execute')
        prepare_world();return
    if args.execute and args.ack!='SIMULATION_ONLY':
        ap.error('--execute requires --ack SIMULATION_ONLY')
    validate_common_args(ap,args)
    if args.legacy_planning and args.scale==1.:
        args.scale=3.  # v1 default for this script
    if not 2<=args.delay_max<=30:ap.error('--delay-max must be 2..30')
    rclpy.init()
    node=DualExchange(args)
    try:
        node.run(args.execute)
    except Exception:
        print('\nSTOP: failed at stage:',node.current_stage)
        print('Do not rerun from current robot pose; retain current scene for diagnosis, or restart a clean simulation.')
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
