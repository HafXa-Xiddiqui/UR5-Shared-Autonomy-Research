#!/usr/bin/env python3
"""Simulation-only C2 stop-at-waypoint retiming and synchronized two-robot trial.

Inputs: results/ur5_conflict_plan.json and results/ur7e_local_repair_plan.json.
Default is PREVIEW ONLY. `--execute --ack SIMULATION_ONLY` is required for motion.

This is NOT true time-optimal/quintic through-velocity blending: each waypoint
has zero velocity and acceleration. Not appropriate for physical robot use.
"""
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
from moveit_msgs.msg import RobotState, PlanningSceneComponents
from moveit_msgs.srv import GetStateValidity, GetPlanningScene
from action_msgs.msg import GoalStatus

RESULTS = Path(__file__).resolve().parents[1] / 'results'
ROBOTS = ('ur5', 'ur7e')
JOINTS = ('shoulder_pan_joint','shoulder_lift_joint','elbow_joint',
          'wrist_1_joint','wrist_2_joint','wrist_3_joint')
EXPECTED = {r: [f'{r}_{j}' for j in JOINTS] for r in ROBOTS}


def read_plan(file, robot):
    p = json.loads((RESULTS / file).read_text())
    names = p['joint_names']
    if len(names) != 6 or set(names) != set(EXPECTED[robot]):
        raise RuntimeError(f'{file}: unexpected joints')
    pts = p['waypoints']
    if len(pts) < 3:
        raise RuntimeError(f'{file}: insufficient waypoints')
    prev = -1.0
    for x in pts:
        t = float(x['time'])
        q = x['positions']
        if not math.isfinite(t) or t <= prev or t < 0 or len(q) != 6 or not all(math.isfinite(float(v)) for v in q):
            raise RuntimeError(f'{file}: malformed waypoints')
        prev = t
    if abs(float(p['duration']) - prev) > .001:
        raise RuntimeError(f'{file}: duration mismatch')
    return p


def smoothstep(s):
    return s*s*s*(10 + s*(-15 + 6*s))


def interpolate(plan, t, derivatives=False):
    pts = plan['waypoints']
    if t <= pts[0]['time']:
        q = dict(zip(plan['joint_names'], pts[0]['positions']))
        z = {n:0.0 for n in plan['joint_names']}
        return (q,z,z) if derivatives else q
    if t >= pts[-1]['time']:
        q = dict(zip(plan['joint_names'], pts[-1]['positions']))
        z = {n:0.0 for n in plan['joint_names']}
        return (q,z,z) if derivatives else q
    lo, hi = 0, len(pts)-1
    while hi-lo > 1:
        mid = (hi+lo)//2
        if pts[mid]['time'] <= t:
            lo = mid
        else:
            hi = mid
    a,b = pts[lo], pts[hi]
    s = (t-a['time'])/(b['time']-a['time'])
    k = smoothstep(s)
    dt = b['time'] - a['time']
    dk = 30*s*s*(1-s)*(1-s)
    d2k = 60*s - 180*s*s + 120*s*s*s
    q = {n: float(x) + k*(float(y)-float(x)) for n,x,y in zip(plan['joint_names'],a['positions'],b['positions'])}
    if not derivatives:
        return q
    v = {n: dk*(float(y)-float(x))/dt for n,x,y in zip(plan['joint_names'],a['positions'],b['positions'])}
    acc = {n: d2k*(float(y)-float(x))/(dt*dt) for n,x,y in zip(plan['joint_names'],a['positions'],b['positions'])}
    return q,v,acc


def required_scale(plans, speed_limit, accel_limit):
    # quintic smoothstep max first derivative = 1.875; max |second| ~= 5.7735
    k = 1.0
    for p in plans.values():
        pts = p['waypoints']
        for a,b in zip(pts[:-1],pts[1:]):
            dt = b['time']-a['time']
            for q0,q1 in zip(a['positions'],b['positions']):
                dq = abs(q1-q0)
                k = max(k, 1.875*dq/(dt*speed_limit),
                        math.sqrt(5.774*dq/(dt*dt*accel_limit)))
    return max(1.0, 1.20*k)  # 20% margin for interpolation model


def make_goals(plans, scale, sample_step):
    out = {}
    for robot,p in plans.items():
        target_duration = p['duration']*scale
        count = max(2, math.ceil(target_duration/sample_step))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(p['joint_names'])
        for i in range(count+1):
            t = target_duration*i/count
            q,v,a = interpolate(p, t/scale, derivatives=True)
            pt = JointTrajectoryPoint()
            pt.positions = [q[n] for n in p['joint_names']]
            # Explicit derivatives instruct JTC to spline-interpolate rather than
            # fall back to linear interpolation of position-only points.
            pt.velocities = [v[n]/scale for n in p['joint_names']]
            pt.accelerations = [a[n]/(scale*scale) for n in p['joint_names']]
            ns = round(t*1e9)
            pt.time_from_start.sec = ns//1000000000
            pt.time_from_start.nanosec = ns%1000000000
            goal.trajectory.points.append(pt)
        out[robot] = goal
    return out


class Supervisor(Node):
    def __init__(self):
        super().__init__('dual_repair_sim_trial')
        self.current = {}
        self.last_update = 0.0
        self.create_subscription(JointState, '/joint_states', self.on_joint, 10)
        self.validity = self.create_client(GetStateValidity, '/check_state_validity')
        self.scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.actions = {
            r: ActionClient(self, FollowJointTrajectory,
                            f'/{r}/joint_trajectory_controller/follow_joint_trajectory')
            for r in ROBOTS
        }

    def on_joint(self, msg):
        if len(msg.name) == len(msg.position) and len(set(msg.name)) == len(msg.name):
            d = dict(zip(msg.name,msg.position))
            if all(set(names).issubset(d) for names in EXPECTED.values()):
                self.current = d
                self.last_update = time.monotonic()

    def wait(self, predicate, limit):
        end = time.monotonic()+limit
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.03)
            if predicate():
                return True
        return predicate()

    def service(self, client, request, timeout=4):
        f = client.call_async(request)
        if not self.wait(f.done, timeout):
            raise RuntimeError('MoveIt service timed out')
        if f.result() is None:
            raise RuntimeError('MoveIt service error')
        return f.result()

    def check(self, state):
        req = GetStateValidity.Request()
        req.group_name = 'both_arms'
        req.robot_state = RobotState()
        names = EXPECTED['ur5']+EXPECTED['ur7e']
        req.robot_state.joint_state.name = names
        req.robot_state.joint_state.position = [float(state[n]) for n in names]
        return self.service(self.validity, req).valid

    def check_scene(self):
        if not self.scene.wait_for_service(timeout_sec=8):
            raise RuntimeError('Planning-scene inspection service unavailable')
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        response = self.service(self.scene, req)
        names = {x.id for x in response.scene.world.collision_objects}
        if len(names) < 14:
            raise RuntimeError(f'Planning scene has {len(names)} objects; expected 14. Import scene first.')
        print(f'PASS: {len(names)} MoveIt world objects')

    def validate(self, plans, scale, collision_step, skew):
        max_duration = max(x['duration'] for x in plans.values())*scale
        shifts = (0.0, -skew, skew) if skew > 0 else (0.0,)
        count = max(1, math.ceil((max_duration+skew)/collision_step))
        total = 0
        for shift in shifts:
            for i in range(count+1):
                t = (max_duration+skew)*i/count
                # A relative launch-time offset: positive = UR7e starts later.
                a = interpolate(plans['ur5'], t/scale)
                b = interpolate(plans['ur7e'], (t-shift)/scale)
                state = dict(a)
                state.update(b)
                total += 1
                if not self.check(state):
                    raise RuntimeError(f'COLLISION DETECTED at t={t:.3f}s, UR7e launch offset {shift:+.3f}s; DO NOT EXECUTE')
        return total

    def execute(self, goals, plans):
        for r in ROBOTS:
            if not self.actions[r].wait_for_server(timeout_sec=5):
                raise RuntimeError(f'{r}: action server unavailable')
        if time.monotonic()-self.last_update > 1.0:
            raise RuntimeError('Joint feedback stale')
        for r,p in plans.items():
            e = max(abs(self.current[n]-q) for n,q in zip(p['joint_names'],p['start']))
            if e > 0.01:
                raise RuntimeError(f'{r}: current state differs from planned start by {e:.4f}rad')
        print('Sending two simulation controller goals ...')
        send = {r:self.actions[r].send_goal_async(goals[r]) for r in ROBOTS}
        if not self.wait(lambda: all(f.done() for f in send.values()), 8):
            raise RuntimeError('Goal acceptance timeout — inspect Gazebo')
        handles = {r:f.result() for r,f in send.items()}
        if not all(h is not None and h.accepted for h in handles.values()):
            for h in handles.values():
                if h and h.accepted:
                    h.cancel_goal_async()
            raise RuntimeError('One or both goals rejected')
        future = {r:h.get_result_async() for r,h in handles.items()}
        deadline = max(goals[r].trajectory.points[-1].time_from_start.sec for r in ROBOTS)+15
        if not self.wait(lambda: all(f.done() for f in future.values()), deadline):
            for h in handles.values():
                h.cancel_goal_async()
            raise RuntimeError('Execution timed out — inspect Gazebo')
        for r,f in future.items():
            res = f.result()
            code = res.result.error_code if res and res.result else None
            print(f'{r}: status={res.status if res else "missing"}, controller_error_code={code}')
            if res is None or res.status != GoalStatus.STATUS_SUCCEEDED or code != 0:
                raise RuntimeError(f'{r}: execution not successful')
        self.wait(lambda: False, 0.3)
        for r,p in plans.items():
            goal = p['waypoints'][-1]['positions']
            error = max(abs(self.current[n]-q) for n,q in zip(p['joint_names'],goal))
            print(f'{r}: final joint feedback error = {error:.6f} rad')
            if error > 0.02:
                raise RuntimeError('Final joint position error exceeds tolerance')
        print('PASS: Both simulation controllers completed their motions.')


def main():
    arg = argparse.ArgumentParser()
    arg.add_argument('--execute', action='store_true')
    arg.add_argument('--ack', default='', help='Must be SIMULATION_ONLY for execution')
    arg.add_argument('--speed-limit',type=float,default=0.20)
    arg.add_argument('--accel-limit',type=float,default=0.10)
    arg.add_argument('--sample-step',type=float,default=0.05)
    arg.add_argument('--collision-step',type=float,default=0.01)
    arg.add_argument('--skew',type=float,default=0.20)
    args = arg.parse_args()
    if args.execute and args.ack != 'SIMULATION_ONLY':
        arg.error('Execution requires --ack SIMULATION_ONLY; do not use on real hardware')
    if not (0 < args.speed_limit <= 0.35 and 0 < args.accel_limit <= 0.4 and
            0.01 <= args.sample_step <= 0.1 and 0.005 <= args.collision_step <= .02 and
            0.0 <= args.skew <= .3):
        arg.error('Invalid safety/sampling parameter')

    report = json.loads((RESULTS/'local_repair_report.json').read_text())
    if report.get('status')!='SAMPLED_COLLISION_FREE_NOT_EXECUTABLE':
        raise RuntimeError('Local repair report is not a sampled pass')
    plans = {
        'ur5': read_plan('ur5_conflict_plan.json','ur5'),
        'ur7e': read_plan('ur7e_local_repair_plan.json','ur7e'),
    }
    scale = required_scale(plans,args.speed_limit,args.accel_limit)
    goals = make_goals(plans,scale,args.sample_step)
    print(f'Quintic stop-at-waypoint retiming; common time scale: {scale:.2f}x')
    for r,p in plans.items():
        print(f'{r}: {len(goals[r].trajectory.points)} samples; duration {p["duration"]*scale:.2f}s')
    print('NOTE: zero velocity/acceleration at every knot; C2, but stop-go and not time-optimal.')
    print('NOTE: planning scene is a snapshot; no online collision guard; SIMULATION ONLY.')

    rclpy.init()
    node = Supervisor()
    try:
        if not node.validity.wait_for_service(timeout_sec=10):
            raise RuntimeError('MoveIt /check_state_validity unavailable')
        if not node.wait(lambda: bool(node.current), 10):
            raise RuntimeError('No combined 12-joint feedback')
        node.check_scene()
        for r,p in plans.items():
            e=max(abs(node.current[n]-q) for n,q in zip(p['joint_names'],p['start']))
            print(f'{r}: start error {e:.6f}rad')
            if e>0.01:
                raise RuntimeError(f'{r}: saved plan does not match live robot state')
        print('Checking combined retimed trajectories, including +/- launch skew ...')
        total = node.validate(plans,scale,args.collision_step,args.skew)
        print(f'PASS: {total} sampled combined states valid at {args.collision_step:.3f}s')
        result_file = RESULTS/'smoothed_repair_preflight.json'
        result_file.write_text(json.dumps({
            'status':'SAMPLED_PASS_ONLY', 'scale':scale, 'sampled_states':total,
            'collision_dt':args.collision_step, 'launch_skew':args.skew,
            'durations':{r:p['duration']*scale for r,p in plans.items()},
            'execution_performed':False,
            'warning':'No continuous collision certificate or online collision protection; SIMULATION ONLY.'
        },indent=2))
        if args.execute:
            node.execute(goals,plans)
            data=json.loads(result_file.read_text())
            data['execution_performed']=True
            data['status']='SIMULATION_EXECUTION_PASSED'
            result_file.write_text(json.dumps(data,indent=2))
        else:
            print('DRY RUN PASSED. No robot motion. To execute in Gazebo only:')
            print('  python3 multi_robot_shared_autonomy/scripts/prepare_execute_repair.py --execute --ack SIMULATION_ONLY')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
