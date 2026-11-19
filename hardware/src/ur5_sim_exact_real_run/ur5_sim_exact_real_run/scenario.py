"""Experimental port of MOCK virtual-blocker RRTConnect→stop→replan→continue.

Only a *virtual* planning-scene obstacle. Nothing is sensed in the real world.
No safety-rated collision/stop claims. The original mock Servo JointJog code
cannot command the real scaled trajectory controller. Instead, one explicit
supervised RRTConnect trajectory is CANCELED, actual stationary feedback is
verified, then the virtual box is inserted and a new RRTConnect route planned.
"""
import argparse
import hashlib
import json
import math
import os
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint,
                             PlanningScene, PlanningSceneComponents, RobotTrajectory)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetPositionFK, GetMotionPlan
from shape_msgs.msg import SolidPrimitive

from ur5_real_return_start.main import (RealStart, resample_joint_trajectory)
from .logic import (JOINTS, maxdiff, segment_length, length, path_fraction,
                    sample_at_fraction, within_envelope)

# ORIGINAL is never modified, and this package never switches controllers.
DEFAULT_REVIEW=Path.home()/'ur5_reactive_ws'/'sim_start_replay_preview.json'
VIRTUAL_BOX='ur5_sim_start_exact_preview_box'
MIN_CANCEL_PROGRESS=.18
MAX_CANCEL_PROGRESS=.45
MAX_LIVE_DISTANCE_FROM_REVIEW=.010

# Exact goal-offset and virtual-box search *parameters* from the successful
# v1.8.1 MOCK simulation. Starts from current real joints, NEVER resets hardware.
MOCK_TARGET_OFFSETS = (
    (.80,-.15,.40,.05,.30,0), (-.80,-.15,.40,.05,-.30,0),
    (.60,.10,-.40,.15,.25,0), (-.60,.10,-.40,-.15,-.25,0),
    (.32,0,0,0,0,0), (-.32,0,0,0,0,0),
    (.20,.08,0,0,0,0), (-.20,-.08,0,0,0,0),
    (.20,0,.12,0,0,0), (-.20,0,-.12,0,0,0),
    (0,.12,0,0,0,0), (0,-.12,0,0,0,0),
)
MOCK_BOX_FRACTIONS=(.35,.50,.60,.67,.75,.77,.87)
MOCK_BOX_LINKS=('wrist_3_link','wrist_2_link','forearm_link')
MOCK_BOX_SIZES=(.055,.075,.095)

def mock_goal_candidates(start, scale):
    if not math.isfinite(scale) or not 0 < scale <= 1.0:
        raise ValueError('scale must be in (0,1]')
    for i, offset in enumerate(MOCK_TARGET_OFFSETS,1):
        goal={n:float(start[n])+scale*offset[j] for j,n in enumerate(JOINTS)}
        yield i, goal

def _goal_constraints(goal):
    c=Constraints()
    for name in JOINTS:
        j=JointConstraint()
        j.joint_name=name
        j.position=float(goal[name])
        j.tolerance_above=.005
        j.tolerance_below=.005
        j.weight=1.0
        c.joint_constraints.append(j)
    return c


def _states_from_trajectory(traj):
    if set(traj.joint_names)!=set(JOINTS):
        raise RuntimeError('Unexpected joint names in trajectory')
    return list(resample_joint_trajectory(traj,max_step=.008))


def _traj_hash(traj):
    data={'joints': list(traj.joint_names),
          'points':[(list(p.positions),
                     int(p.time_from_start.sec)*1000000000+int(p.time_from_start.nanosec))
                    for p in traj.points]}
    return hashlib.sha256(json.dumps(data,sort_keys=True).encode()).hexdigest()


class RealReactive(RealStart):
    def __init__(self):
        super().__init__()
        self.get_logger().info('EXACT-SIM START/GOAL CONFIGURATION REPLAY: READ-ONLY, NO MOTION')
        self.fk_srv=self.create_client(GetPositionFK,'/compute_fk')
        self.scene_srv=self.create_client(ApplyPlanningScene,'/apply_planning_scene')
        self.get_scene_srv=self.create_client(GetPlanningScene,'/get_planning_scene')
        self.virtual_inserted=False
        self.extended_preview=False

    def wait_extended_services(self):
        self.wait_services()
        for s in (self.fk_srv,self.scene_srv,self.get_scene_srv):
            if not s.wait_for_service(timeout_sec=8):
                raise RuntimeError(f'Needed MoveIt service missing: {s.srv_name}')

    def objects(self):
        req=GetPlanningScene.Request()
        req.components.components=PlanningSceneComponents.WORLD_OBJECT_NAMES
        return {o.id for o in self.call(self.get_scene_srv,req).scene.world.collision_objects}

    def tool_position(self, q, link="tool0"):
        req=GetPositionFK.Request()
        req.header.frame_id='base_link'
        req.fk_link_names=[link]
        req.robot_state=self.robot_state(q)
        ans=self.call(self.fk_srv,req)
        if ans.error_code.val != 1 or not ans.pose_stamped:
            raise RuntimeError(f'MoveIt FK failed for {link}')
        p=ans.pose_stamped[0].pose.position
        return [float(p.x),float(p.y),float(p.z)]

    def virtual_box(self, xyz=None, size=.025):
        # Never overwrite or remove a pre-existing object with the same name.
        if xyz is not None and VIRTUAL_BOX in self.objects():
            raise RuntimeError('Virtual obstacle ID already exists. Aborting, no overwrite.')
        if xyz is None and not self.virtual_inserted:
            return
        obj=CollisionObject()
        obj.id=VIRTUAL_BOX
        obj.header.frame_id='base_link'
        obj.operation=CollisionObject.ADD if xyz is not None else CollisionObject.REMOVE
        if xyz is not None:
            primitive=SolidPrimitive()
            primitive.type=SolidPrimitive.BOX
            primitive.dimensions=[float(size)]*3
            pose=Pose()
            pose.position.x,pose.position.y,pose.position.z=map(float,xyz)
            pose.orientation.w=1.0
            obj.primitives=[primitive]
            obj.primitive_poses=[pose]
        scene=PlanningScene()
        scene.is_diff=True
        scene.robot_state.is_diff=True
        scene.world.collision_objects=[obj]
        request=ApplyPlanningScene.Request()
        request.scene=scene
        resp=self.call(self.scene_srv,request,timeout=12.0)
        if not resp.success:
            raise RuntimeError('Planning-scene update rejected')
        self.virtual_inserted = xyz is not None
        if (VIRTUAL_BOX in self.objects()) != self.virtual_inserted:
            raise RuntimeError('Planning-scene object readback does not match requested operation')
        self.spin(.2)

    def plan(self, start, goal, time_budget=10.0):
        if not self.is_valid(start) or not self.is_valid(goal):
            raise RuntimeError('Start or goal collision/invalid in current MoveIt scene')
        req=GetMotionPlan.Request()
        m=req.motion_plan_request
        m.group_name='ur_manipulator'
        m.pipeline_id='ompl'
        m.planner_id='RRTConnectkConfigDefault'
        m.allowed_planning_time=float(time_budget)
        m.num_planning_attempts=3
        m.max_velocity_scaling_factor=.015
        m.max_acceleration_scaling_factor=.015
        m.start_state=self.robot_state(start)
        m.goal_constraints=[_goal_constraints(goal)]
        response=self.call(self.plan_client,req,timeout=max(20.,time_budget*3+5)).motion_plan_response
        if response.error_code.val != 1:
            raise RuntimeError(f'RRTConnect failed: MoveIt code {response.error_code.val}')
        traj=response.trajectory.joint_trajectory
        states=self.validate_path(traj,start,goal)
        return response.trajectory,states

    def validate_path(self, traj, start, goal):
        if len(traj.points)<2:
            raise RuntimeError('Planner produced too few waypoints')
        states=_states_from_trajectory(traj)
        if maxdiff(states[0],start)>.010 or maxdiff(states[-1],goal)>.015:
            raise RuntimeError('Plan start/end differs from requested state')
        within_envelope(states,start,
                        max_departure=4.5 if getattr(self,'return_route_preview',False) else (4.5 if self.extended_preview else .18),
                        max_path=12.0 if getattr(self,'return_route_preview',False) else (6.5 if self.extended_preview else .55))
        for i,q in enumerate(states):
            if not self.is_valid(q):
                raise RuntimeError(f'Collision state in planned path sample {i}')
        return states

    def select_blocker(self,initial_states,goal,stop_q,start_q):
        """Replay v1.8.1 mid-path wrist/forearm geometry and sizes in real MoveIt.

        The box is VIRTUAL, cleared after each check. We require the original
        path to be blocked, the predicted stopped pose to remain collision-free,
        and a valid alternative route from the predicted stop to the same goal.
        """
        from collections import Counter
        if VIRTUAL_BOX in self.objects():
            raise RuntimeError('Demo virtual obstacle ID already exists; no overwrite')
        rejected=Counter()
        for frac in MOCK_BOX_FRACTIONS:
            mid=sample_at_fraction(initial_states,frac)
            for link in MOCK_BOX_LINKS:
                xyz=self.tool_position(mid,link)
                for size in MOCK_BOX_SIZES:
                    rejected['tested']+=1
                    try:
                        self.virtual_box(xyz,size)
                        if not self.is_valid(start_q) or not self.is_valid(stop_q):
                            rejected['stop_collision']+=1
                            continue
                        if not self.is_valid(goal):
                            rejected['goal_collision']+=1
                            continue
                        if self.is_valid(mid):
                            rejected['does_not_block_midpath']+=1
                            continue
                        # The first waypoint is NOT an obstacle-perception sensor;
                        # this mirrors the mock's known-ahead-of-time scenario.
                        early=sample_at_fraction(initial_states,.05)
                        if not self.is_valid(early):
                            rejected['early_collision']+=1
                            continue
                        try:
                            alternative,alt_states=self.plan(stop_q,goal,time_budget=5.0)
                        except (RuntimeError,ValueError):
                            rejected['replan_failed']+=1
                            continue
                        self.get_logger().info(
                            f'MOCK GEOMETRY REPLAY FOUND: link={link}, fraction={frac:.2f}, '
                            f'box={size*100:.1f}cm, alternative_states={len(alt_states)}')
                        return {'center_m':xyz,'size_m':size,
                                'lookahead_fraction':frac,'link':link}, alternative, alt_states
                    finally:
                        self.virtual_box(None)
        counts=', '.join(f'{k}={v}' for k,v in sorted(rejected.items()))
        raise RuntimeError(f'No feasible original-simulation virtual blocker ({counts}). '
                           'This real start configuration/scene differs from mock. NO MOTION SENT.')

    def publish_plan(self,traj,first_state):
        motion=RobotTrajectory()
        motion.joint_trajectory=traj
        self.show_plan(motion,self.robot_state(first_state))

    def ensure_physical_preview(self):
        # Planning only: do not require robot program or controller to be running.
        # We still require actual UR hardware and fresh stationary measured joints.
        from controller_manager_msgs.srv import ListHardwareComponents
        hardware = self.call(self.hw, ListHardwareComponents.Request()).component
        plugins = [getattr(h, 'plugin_name', '') for h in hardware]
        if not plugins or any('mock_components' in p for p in plugins) or not any(
                'URPositionHardwareInterface' in p for p in plugins):
            raise RuntimeError(f'Expected REAL UR driver; refusing mock/unknown hardware: {plugins}')
        self.spin(.25)
        q = self.actual_joints()
        if self.joint_velocities is None or max(self.joint_velocities.values()) > .025:
            raise RuntimeError('Current robot not confirmed stationary for preview')
        return q

    def in_original_upper_workspace(self, q, margin=0.0):
        x, y, z = self.tool_position(q, 'tool0')
        return (-1.0+margin <= x <= 1.0-margin and
                -1.0+margin <= y <= 1.0-margin and
                self.min_z+margin <= z <= 1.25-margin)

    def choose_original_start(self, mode):
        starts = {
            'bent-sim': dict(zip(JOINTS,(0.0,-1.2,1.1,-1.5,-1.2,0.0))),
            'real-snapshot':dict(zip(JOINTS,(-1.5166,-0.5451,-0.8043,-0.1099,-1.3807,1.2370)))
        }
        if mode == 'auto':
            # Hardware only: avoid unnecessarily large initialization travel.
            # This changes automatic selection from the original mock order;
            # use --start bent-sim to reproduce the exact old mock start.
            live = self.actual_joints()
            choices = tuple(sorted(starts, key=lambda name: maxdiff(live, starts[name])))
            self.get_logger().warn(
                'HARDWARE AUTO chooses nearest valid original start by max joint difference; '
                'use an explicit --start bent-sim or --start real-snapshot for reproducibility')
        else:
            choices = (mode,)
        for name in choices:
            q = starts[name]
            if self.is_valid(q) and self.in_original_upper_workspace(q,.015):
                self.get_logger().info(f'ORIGINAL v1.8.1 START SELECTED: {name}')
                return name,q
            self.get_logger().warn(f'Simulation start {name} INVALID in current scene/workspace')
        raise RuntimeError('No original simulation start valid under current MoveIt scene and TCP bounds')

    def check_upper_path(self, samples, label):
        for i,q in enumerate(samples):
            if not self.in_original_upper_workspace(q):
                raise RuntimeError(f'{label}: tool0 outside original upper workspace at sample {i}')

    def stage_review(self, args):
        self.min_z=float(args.min_z)
        physical = self.ensure_physical_preview()
        sim_name,sim_start = self.choose_original_start(args.start)
        initial_distance=maxdiff(physical,sim_start)
        self.get_logger().warn(f'SIM START DIFFERENCE: maximum joint displacement = {initial_distance:.4f} rad; '
                               'this is NOT a small movement. Route is for visual review ONLY.')
        if not self.is_valid(physical):
            raise RuntimeError('Real measured robot state is invalid in current MoveIt model')
        self.extended_preview=True
        self.return_route_preview=True
        if initial_distance <= .020:
            return_route=None
            return_states=[physical,sim_start]
            self.get_logger().info('Real robot already within +/-0.020 rad of simulation start (NOT a motion authorization)')
        else:
            return_route,return_states=self.plan(physical,sim_start,time_budget=15.0)
            self.check_upper_path(return_states,'REAL-TO-SIM-START RETURN PATH')
            self.get_logger().info(f'RETURN-TO-SIM-START PLAN PASS: {len(return_states)} samples; NO MOTION')
        self.return_route_preview=False
        self.extended_preview=True
        chosen=None
        for offset_index,goal in mock_goal_candidates(sim_start,1.0):
            if any(abs(v)>4.5 for v in goal.values()) or not self.is_valid(goal):
                continue
            try:
                path,states=self.plan(sim_start,goal,time_budget=9.0)
                self.check_upper_path(states,'ORIGINAL SIM GOAL PATH')
                chosen=(offset_index,goal,path,states)
                break
            except RuntimeError as exc:
                self.get_logger().warn(f'Original goal offset {offset_index} rejected: {exc}')
        if chosen is None:
            raise RuntimeError('None of the original v1.8.1 goal offsets has a valid RRTConnect path')
        idx,goal,trajectory,states=chosen
        self.get_logger().info(f'ORIGINAL v1.8.1 GOAL SELECTED: offset index={idx}, scale=1.0')
        review_stop=sample_at_fraction(states,.05)
        scenario,alt,alt_states=self.select_blocker(states,goal,review_stop,sim_start)
        self.check_upper_path(alt_states,'ALTERNATIVE REPLAN PATH')
        if maxdiff(self.actual_joints(),physical)>.010:
            raise RuntimeError('Physical UR5 moved during preview; discard plan')
        if return_route is not None:
            self.publish_plan(return_route.joint_trajectory,physical)
        else:
            self.publish_plan(trajectory.joint_trajectory,sim_start)
        record={
            'schema':'ur5_original_sim_start_preview_v1',
            'mode':'PLANNING_ONLY_NEVER_EXECUTE',
            'created_utc':datetime.now(timezone.utc).isoformat(),
            'simulation_start_selection':sim_name,
            'measured_real_start_rad':physical,
            'simulation_start_rad':sim_start,
            'simulation_goal_offset_index':idx,
            'simulation_goal_rad':goal,
            'max_start_difference_rad':initial_distance,
            'simulation_start_tolerance_rad':.020,
            'virtual_obstacle':scenario,
            'return_to_sim_start_trajectory':self.stored_trajectory(return_route) if return_route else None,
            'original_rrt_trajectory':self.stored_trajectory(trajectory),
            'replan_preview_samples':len(alt_states),
            'warning':'Simulation scenario preview only. No motion, physical obstacle sensing, safety-rated stop, or full original Servo behavior.'
        }
        dest=Path(args.preview).expanduser().resolve()
        if dest.exists() and not args.overwrite:
            raise RuntimeError(f'Preview file already exists: {dest}; use --overwrite')
        dest.write_text(json.dumps(record,indent=2)+'\n')
        self.get_logger().info(f'ORIGINAL SIM SCENARIO PREVIEW PASS: sim-start={sim_name}, '
                               f'goal-offset={idx}, virtual-obstacle={scenario["size_m"]:.3f}m; '
                               f'NO MOTION SENT. Saved {dest}')
        self.get_logger().warn('DO NOT execute preview trajectories. Large real return must be '
                               'reviewed and retimed using a separately validated supervised execution module.')

    def stage_execute(self,args):
        raise RuntimeError('Physical execution intentionally DISABLED in simulation-replay package. '
                           'The original simulation offsets (up to 0.80 rad) have not been '
                           'validated on the real workcell. Preview only: no motion sent. '
                           'Do not use the mock Servo controller on real hardware.')


def main():
    parser=argparse.ArgumentParser(description='Original v1.8.1 start+goal+virtual-obstacle replay on REAL UR5 model (planning only)')
    parser.add_argument('--execute',action='store_true',help='Disabled, fails closed; no physical execution in this package')
    parser.add_argument('--start',choices=('auto','bent-sim','real-snapshot'),default='auto')
    parser.add_argument('--min-z',type=float,default=0.0,help='Original simulation TCP minimum z')
    parser.add_argument('--preview',default=str(DEFAULT_REVIEW))
    parser.add_argument('--overwrite',action='store_true')
    args=parser.parse_args()
    if args.execute:
        raise SystemExit('REFUSED: Original simulation replay is planning-only; --execute is deliberately unavailable.')
    if not (0.0 <= args.min_z <= 1.20):
        raise SystemExit('--min-z must be 0..1.20')
    rclpy.init()
    node=RealReactive()
    failed=False
    try:
        node.wait_extended_services()
        node.spin(2.5)
        if args.execute:
            node.stage_execute(args)
        else:
            node.stage_review(args)
    except (Exception,KeyboardInterrupt) as e:
        node.get_logger().error(f'REACTIVE DEMO STOPPED: {type(e).__name__}: {e}')
        failed=True
    finally:
        if node.goal_handle is not None:
            node.get_logger().error('Action still active on exit; requesting controller cancellation!')
            node.request_cancel()
            # Never claim that a software cancel guarantees a physical stop.
            node.get_logger().warn('Confirm physical robot stationary on pendant before leaving robot.')
        if node.virtual_inserted:
            try:
                node.virtual_box(None)
                node.get_logger().info('Removed only this demo virtual obstacle')
            except Exception as exc:
                node.get_logger().error(f'Could not remove virtual obstacle: {exc}')
                failed=True
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    if failed:raise SystemExit(1)

if __name__=='__main__':main()
