#!/usr/bin/env python3
"""Planning-only baseline: preserve UR5 trajectory and adapt UR7e's goal.

Run in the existing MultiRobot_Collaboration ROS 2 Jazzy environment.
NEVER sends robot controller goals.
"""
import argparse
import json
import math
import random
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState, Constraints, JointConstraint
from moveit_msgs.srv import GetMotionPlan, GetStateValidity

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / 'results'
JOINTS = ('shoulder_pan_joint','shoulder_lift_joint','elbow_joint',
          'wrist_1_joint','wrist_2_joint','wrist_3_joint')
NAMES = {r: [f'{r}_{j}' for j in JOINTS] for r in ('ur5', 'ur7e')}


class GoalAdapter(Node):
    def __init__(self):
        super().__init__('ur7e_goal_adaptation_baseline')
        self.current = None
        self.create_subscription(JointState, '/joint_states', self.on_state, 10)
        self.valid_client = self.create_client(GetStateValidity, '/check_state_validity')
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.calls = 0

    def on_state(self, msg):
        if len(msg.name) != len(msg.position):
            return
        data = dict(zip(msg.name, msg.position))
        if all(set(v).issubset(data) for v in NAMES.values()):
            self.current = data

    def call(self, client, request, timeout=25.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError('MoveIt service call timed out or failed')
        return future.result()

    def valid(self, state):
        req = GetStateValidity.Request()
        req.group_name = 'both_arms'
        req.robot_state = RobotState()
        names = NAMES['ur5'] + NAMES['ur7e']
        req.robot_state.joint_state.name = names
        req.robot_state.joint_state.position = [float(state[n]) for n in names]
        self.calls += 1
        return self.call(self.valid_client, req).valid

    def plan_ur7e(self, start, goal):
        req = GetMotionPlan.Request()
        motion = req.motion_plan_request
        motion.group_name = 'ur7e_arm'
        motion.planner_id = 'RRTConnectkConfigDefault'
        motion.allowed_planning_time = 5.0
        motion.num_planning_attempts = 1
        motion.max_velocity_scaling_factor = 0.1
        motion.max_acceleration_scaling_factor = 0.1
        motion.start_state = RobotState()
        all_names = NAMES['ur5'] + NAMES['ur7e']
        motion.start_state.joint_state.name = all_names
        motion.start_state.joint_state.position = [start[n] for n in all_names]
        constraints = Constraints()
        for name in NAMES['ur7e']:
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(goal[name])
            jc.tolerance_above = 0.001
            jc.tolerance_below = 0.001
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        motion.goal_constraints = [constraints]
        response = self.call(self.plan_client, req, timeout=15.0).motion_plan_response
        if response.error_code.val != 1:
            return None
        traj = response.trajectory.joint_trajectory
        if set(traj.joint_names) != set(NAMES['ur7e']) or len(traj.points) < 2:
            return None
        pts = []
        for p in traj.points:
            t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            vals = list(p.positions)
            if len(vals) != 6 or not math.isfinite(t) or not all(map(math.isfinite, vals)):
                return None
            pts.append({'time': t, 'positions': vals})
        if any(b['time'] <= a['time'] for a,b in zip(pts, pts[1:])):
            return None
        return {'robot':'ur7e', 'planner':'RRTConnectkConfigDefault',
                'joint_names':list(traj.joint_names),
                'start':[start[n] for n in traj.joint_names],
                'goal':[goal[n] for n in traj.joint_names],
                'duration':pts[-1]['time'], 'planning_time':response.planning_time,
                'waypoints':pts}

    @staticmethod
    def interpolate(plan, t):
        pts = plan['waypoints']
        if t <= pts[0]['time']:
            q = pts[0]['positions']
        elif t >= pts[-1]['time']:
            q = pts[-1]['positions']
        else:
            lo, hi = 0, len(pts) - 1
            while hi - lo > 1:
                mid = (lo + hi)//2
                if pts[mid]['time'] <= t:
                    lo = mid
                else:
                    hi = mid
            a, b = pts[lo], pts[hi]
            u = (t-a['time'])/(b['time']-a['time'])
            q = [x+u*(y-x) for x,y in zip(a['positions'], b['positions'])]
        return dict(zip(plan['joint_names'], q))

    def check_pair(self, start, ur5, ur7e, dt, stop_first=False):
        duration = max(ur5['duration'], ur7e['duration'])
        count = max(1, math.ceil(duration/dt))
        times = [duration*i/count for i in range(count+1)]
        invalid = []
        for t in times:
            state = dict(start)
            state.update(self.interpolate(ur5,t))
            state.update(self.interpolate(ur7e,t))
            if not self.valid(state):
                invalid.append(t)
                if stop_first:
                    break
        return {'samples_checked':len(times) if not stop_first else None,
                'invalid_samples':len(invalid),
                'first_conflict_time': invalid[0] if invalid else None,
                'last_conflict_time': invalid[-1] if invalid else None}

    def run(self, args):
        for client, label in [(self.valid_client, 'collision'), (self.plan_client, 'planning')]:
            if not client.wait_for_service(timeout_sec=10):
                raise RuntimeError(f'MoveIt {label} service unavailable')
        expiry = time.monotonic()+10
        while self.current is None and time.monotonic() < expiry:
            rclpy.spin_once(self,timeout_sec=0.1)
        if self.current is None:
            raise RuntimeError('Combined 12-joint feedback not available')
        candidate = json.loads((RESULTS/'conflict_candidate.json').read_text())
        ur5 = json.loads((RESULTS/'ur5_conflict_plan.json').read_text())
        ur7e_original = json.loads((RESULTS/'ur7e_conflict_plan.json').read_text())
        expected = NAMES['ur5']+NAMES['ur7e']
        start = dict(self.current)
        if set(ur5['joint_names']) != set(NAMES['ur5']) or set(ur7e_original['joint_names']) != set(NAMES['ur7e']):
            raise RuntimeError('Unexpected joint names in saved plans')
        max_start_error = max(abs(start[n]-candidate['start'][n]) for n in expected)
        if max_start_error > 0.03:
            raise RuntimeError(f'Scene/robot state changed (start error {max_start_error:.3f} rad); regenerate conflict plans')
        if not self.valid(start):
            raise RuntimeError('Current combined start is collision-invalid')
        original_goal = candidate['ur7e_goal']
        original_combined = dict(start)
        original_combined.update(candidate['ur5_goal'])
        original_combined.update(original_goal)
        if self.valid(original_combined):
            raise RuntimeError('Original conflict disappeared; planning scene may have changed')
        print(f'Original conflict confirmed; start error {max_start_error:.6f} rad')
        print('UR5 is fixed. UR7e goal adaptation is PLANNING ONLY.\n')
        rng = random.Random(args.seed)
        best = None
        evaluated = []
        start_wall = time.monotonic()
        for i in range(1, args.attempts+1):
            # Progressive, reproducible exploration around the original UR7e goal.
            radius = (0.12, 0.24, 0.40, 0.65, 0.9)[(i-1)%5]
            goal = dict(original_goal)
            for name in NAMES['ur7e'][:5]:
                goal[name] += rng.uniform(-radius, radius)
            # Keep UR7e wrist_3 as in the original pose.
            goal[NAMES['ur7e'][5]] = original_goal[NAMES['ur7e'][5]]
            final_state = dict(original_combined)
            final_state.update(goal)
            if not self.valid(final_state):
                continue
            # Validate goal individually as well.
            individually = dict(start)
            individually.update(goal)
            if not self.valid(individually):
                continue
            plan = self.plan_ur7e(start,goal)
            if plan is None:
                continue
            # Check at 0.05s first; on success, recheck at 0.01s.
            coarse = self.check_pair(start, ur5, plan, dt=0.05, stop_first=True)
            if coarse['invalid_samples']:
                continue
            fine = self.check_pair(start, ur5, plan, dt=0.01, stop_first=True)
            if fine['invalid_samples']:
                continue
            deviation = math.sqrt(sum((goal[n]-original_goal[n])**2 for n in NAMES['ur7e']))
            evaluated.append((deviation,i))
            if best is None or deviation < best[0]:
                best = (deviation,i,plan,goal)
                print(f'Candidate {i}: COLLISION-FREE at sampled states; goal deviation {deviation:.3f} rad')
        elapsed = time.monotonic()-start_wall
        if best is None:
            report = {'status':'NO_SOLUTION_FOUND', 'attempts':args.attempts,
                      'planning_only':True, 'elapsed_wall_s':elapsed,
                      'note':'No sampled collision-free solution found. This is not proof that none exists.'}
            (RESULTS/'goal_adaptation_report.json').write_text(json.dumps(report,indent=2))
            print(f'\nNo compatible trajectory found in {args.attempts} sampled candidates.')
            print('No robot motion commanded.')
            return
        deviation,index,plan,goal = best
        final_report = self.check_pair(start,ur5,plan,dt=0.01,stop_first=False)
        result = {
            'status':'SAMPLED_COLLISION_FREE' if final_report['invalid_samples']==0 else 'INVALID',
            'planning_only':True, 'execution_performed':False,
            'attempts':args.attempts, 'selected_attempt':index,
            'ur5_original_plan':'ur5_conflict_plan.json',
            'ur7e_original_plan':'ur7e_conflict_plan.json',
            'ur7e_adapted_plan':'ur7e_adapted_plan.json',
            'original_ur7e_goal':original_goal,
            'adapted_ur7e_goal':goal,
            'goal_joint_space_deviation_rad':deviation,
            'adapted_ur7e_duration_s':plan['duration'],
            'elapsed_wall_s':elapsed,
            'sampling_interval_s':0.01,
            'shared_trajectory_check':final_report,
            'limitations':[
                'Discrete sampled collision checking is not continuous collision certification.',
                'New goal may not preserve end-effector/task requirements.',
                'No robot motion was executed.'
            ]
        }
        (RESULTS/'ur7e_adapted_plan.json').write_text(json.dumps(plan,indent=2))
        (RESULTS/'goal_adaptation_report.json').write_text(json.dumps(result,indent=2))
        print('\n===== GOAL ADAPTATION RESULT =====')
        print('Status:',result['status'])
        print('UR5: original plan preserved')
        print('UR7e goal deviation:',f'{deviation:.4f} rad (joint-space L2)')
        print('UR7e adapted trajectory waypoints:',len(plan['waypoints']))
        print('Shared states checked:',final_report['samples_checked'])
        print('Invalid sampled states:',final_report['invalid_samples'])
        print('Output: results/ur7e_adapted_plan.json, results/goal_adaptation_report.json')
        print('PLANNING ONLY — No robot motion commanded')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--attempts',type=int,default=40)
    parser.add_argument('--seed',type=int,default=2026)
    args = parser.parse_args()
    if args.attempts < 1 or args.attempts > 500:
        parser.error('--attempts must be 1..500')
    rclpy.init()
    node = GoalAdapter()
    try:
        node.run(args)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
