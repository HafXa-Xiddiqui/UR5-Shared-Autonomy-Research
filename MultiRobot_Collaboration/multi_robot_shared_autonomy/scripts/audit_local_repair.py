#!/usr/bin/env python3
"""Audits local suffix repair vs full replan. Planning only; never commands robots.
Run in ROS 2 Jazzy with MoveIt /check_state_validity available.
"""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from adapt_conflicting_goal import GoalAdapter, RESULTS, NAMES
from local_trajectory_repair import load_plan


def segments(plan):
    pts = plan['waypoints']
    output = []
    for left, right in zip(pts[:-1], pts[1:]):
        dt = right['time'] - left['time']
        if dt <= 0:
            raise RuntimeError('Non-increasing waypoint time')
        output.append([(b-a)/dt for a,b in zip(left['positions'], right['positions'])])
    return output


def norm(values):
    return math.sqrt(sum(v*v for v in values))


def metrics(plan):
    seg = segments(plan)
    pts = plan['waypoints']
    speed = max(max(abs(v) for v in row) for row in seg)
    # Piecewise-linear trajectories have velocity jumps at every waypoint.
    # This is a descriptive knot-to-knot velocity-change metric, NOT a valid
    # continuous-acceleration estimate for controller execution.
    changes = []
    for i in range(1,len(seg)):
        jump = [b-a for a,b in zip(seg[i-1],seg[i])]
        changes.append({'waypoint_index':i,
                        'time_s':pts[i]['time'],
                        'velocity_jump_norm_rad_s':norm(jump),
                        'velocity_jump_max_joint_rad_s':max(abs(v) for v in jump)})
    length = sum(norm([b-a for a,b in zip(p['positions'],q['positions'])])
                 for p,q in zip(pts[:-1],pts[1:]))
    return {'duration_s':plan['duration'],'waypoints':len(pts),
            'joint_space_path_length_rad':length,
            'max_segment_joint_speed_rad_s':speed,
            'largest_velocity_jumps':sorted(changes,key=lambda x:x['velocity_jump_norm_rad_s'],reverse=True)[:5],
            'changes':changes}


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--dt',type=float,default=0.005,
                    help='Sampling in seconds for combined trajectories (default 0.005)')
    args=ap.parse_args()
    if not 0.001 <= args.dt <= 0.02:
        ap.error('--dt must be between 0.001 and 0.02 s')
    ur5=load_plan('ur5_conflict_plan.json',NAMES['ur5'])
    original=load_plan('ur7e_conflict_plan.json',NAMES['ur7e'])
    baseline=load_plan('ur7e_adapted_plan.json',NAMES['ur7e'])
    repaired=load_plan('ur7e_local_repair_plan.json',NAMES['ur7e'])
    candidate=json.loads((RESULTS/'conflict_candidate.json').read_text())
    report=json.loads((RESULTS/'local_repair_report.json').read_text())
    if report.get('status')!='SAMPLED_COLLISION_FREE_NOT_EXECUTABLE':
        raise RuntimeError('Repair result was not a sampled pass')
    anchor_count=int(repaired['splice']['original_prefix_waypoints'])
    if not 2 <= anchor_count < len(original['waypoints']):
        raise RuntimeError('Invalid splice index')
    # Exact geometric/time prefix preservation is independently verified.
    names=repaired['joint_names']
    old_names=original['joint_names']
    for i in range(anchor_count):
        a=original['waypoints'][i]; b=repaired['waypoints'][i]
        qa=dict(zip(old_names,a['positions']))
        qb=dict(zip(names,b['positions']))
        if abs(a['time']-b['time'])>1e-6 or max(abs(qa[n]-qb[n]) for n in names)>1e-6:
            raise RuntimeError(f'Original prefix mismatch at waypoint {i}')
    all_metrics={label:metrics(plan) for label,plan in
                 [('original',original),('full_replan',baseline),('suffix_repair',repaired)]}
    splice_index=anchor_count-1
    jump=next((x for x in all_metrics['suffix_repair']['changes']
               if x['waypoint_index']==splice_index),None)
    if jump is None:
        raise RuntimeError('Splice has no preceding and following segments')
    print('\n===== SUFFIX REPAIR SPLICE AUDIT =====')
    print(f'Preserved prefix: {anchor_count}/{len(original["waypoints"])} waypoints')
    print(f'Splice at t={repaired["waypoints"][splice_index]["time"]:.3f} s')
    print(f'Velocity jump norm at splice: {jump["velocity_jump_norm_rad_s"]:.5f} rad/s')
    print(f'Maximum single-joint velocity jump: {jump["velocity_jump_max_joint_rad_s"]:.5f} rad/s')
    for label in ('original','full_replan','suffix_repair'):
        m=all_metrics[label]
        print(f'{label}: duration={m["duration_s"]:.3f}s; path length={m["joint_space_path_length_rad"]:.3f}rad; max segment speed={m["max_segment_joint_speed_rad_s"]:.3f}rad/s')
    # There is no safe assertion about actual acceleration for piecewise-linear
    # interpolation at a knot; any nonzero jump is theoretically discontinuous.
    rclpy.init()
    node=GoalAdapter()
    try:
        if not node.valid_client.wait_for_service(timeout_sec=10):
            raise RuntimeError('MoveIt collision service unavailable')
        stop=time.monotonic()+10
        while node.current is None and time.monotonic()<stop:
            rclpy.spin_once(node,timeout_sec=0.1)
        if node.current is None:
            raise RuntimeError('Combined joint state unavailable')
        start=candidate['start']
        err=max(abs(start[n]-node.current[n]) for n in NAMES['ur5']+NAMES['ur7e'])
        if err>0.03:
            raise RuntimeError(f'Saved start is stale (error {err:.4f} rad)')
        print(f'\nCombined collision resampling at {args.dt:.4f}s (planning only)')
        validations={}
        for name,plan in [('full_replan',baseline),('suffix_repair',repaired)]:
            t0=time.monotonic()
            check=node.check_pair(start,ur5,plan,dt=args.dt,stop_first=False)
            validations[name]=check
            print(f'{name}: invalid={check["invalid_samples"]}, wall time={time.monotonic()-t0:.2f}s')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    result={'status':'AUDIT_ONLY_NOT_EXECUTABLE',
            'method':'piecewise-linear waypoint-based splice velocity audit and discrete MoveIt collision resampling',
            'splice':jump,
            'prefix_preserved_waypoints':anchor_count,
            'metrics':{k:{kk:vv for kk,vv in v.items() if kk!='changes'} for k,v in all_metrics.items()},
            'resampling_dt_s':args.dt,'collision_validations':validations,
            'limitations':['Nonzero knot velocity jumps are discontinuities; no velocity-continuous trajectory has been produced.',
                           'No joint acceleration or jerk limits checked.',
                           'No continuous-time collision proof, safety margins or tracking-error envelope.',
                           'No robot motion commanded; do not execute saved repair plan.']}
    out=RESULTS/'local_repair_audit.json'
    out.write_text(json.dumps(result,indent=2))
    print(f'\nSaved audit: {out}')
    if any(x['invalid_samples'] for x in validations.values()):
        print('WARNING: Conflict detected in denser sampling. Replanning required.')
    print('PLANNING ONLY — Do not execute repaired trajectory.')

if __name__=='__main__':
    main()
