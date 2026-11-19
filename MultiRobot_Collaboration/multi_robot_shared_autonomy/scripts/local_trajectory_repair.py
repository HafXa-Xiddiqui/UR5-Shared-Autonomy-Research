#!/usr/bin/env python3
"""Planning-only UR7e suffix repair against UR5's time-dependent trajectory.

Keeps the original UR7e prefix; replans only its remaining suffix to the
previously adapted goal with MoveIt/OMPL RRTConnect. This is a *suffix-repair
baseline*, not an already implemented local segment-only repair algorithm.

No FollowJointTrajectory action clients, publishers, or execution commands.
"""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from adapt_conflicting_goal import GoalAdapter, RESULTS, NAMES

ROBOT_NAMES = NAMES['ur5'] + NAMES['ur7e']


def load_plan(filename, expected_names):
    path = RESULTS / filename
    data = json.loads(path.read_text())
    if set(data['joint_names']) != set(expected_names) or len(data['joint_names']) != 6:
        raise RuntimeError(f'{filename}: unexpected joint names')
    pts = data['waypoints']
    if len(pts) < 2:
        raise RuntimeError(f'{filename}: too few waypoints')
    last = -1.0
    for p in pts:
        t = float(p['time'])
        q = p['positions']
        if not math.isfinite(t) or t < 0 or t <= last or len(q) != 6 or not all(math.isfinite(float(x)) for x in q):
            raise RuntimeError(f'{filename}: bad waypoint times/positions')
        last = t
    if abs(last - float(data['duration'])) > 0.001:
        raise RuntimeError(f'{filename}: duration does not match final waypoint')
    return data


def end_goal(plan):
    return dict(zip(plan['joint_names'], plan['waypoints'][-1]['positions']))


def qdist(q1, q2):
    return math.sqrt(sum((a-b)**2 for a,b in zip(q1,q2)))


def composite(plan, suffix, index):
    """Prefix through original waypoint[index], followed by new RRT suffix.

    The appended suffix is shifted in time to preserve the original prefix.
    It is NOT retimed across the splice; velocity discontinuity is possible.
    """
    prefix = [dict(time=float(p['time']), positions=list(p['positions']))
              for p in plan['waypoints'][:index+1]]
    anchor = prefix[-1]
    # Different MoveIt joint order is supported explicitly.
    s_names = suffix['joint_names']
    original_names = plan['joint_names']
    reordered = lambda values: [dict(zip(s_names, values))[n] for n in original_names]
    if qdist(anchor['positions'], reordered(suffix['waypoints'][0]['positions'])) > 0.005:
        raise RuntimeError('Suffix does not join the preserved prefix')
    # Relative timestamps start at 0 in ordinary MoveIt results; normalize
    # against the actual first timestamp for robustness.
    t0 = suffix['waypoints'][0]['time']
    points = list(prefix)
    for p in suffix['waypoints'][1:]:
        t = anchor['time'] + (p['time'] - t0)
        if t <= points[-1]['time']:
            raise RuntimeError('Non-increasing splice waypoint time')
        points.append({'time': t, 'positions': reordered(p['positions'])})
    return {
        'robot':'ur7e',
        'planner':'preserved_original_prefix + RRTConnect suffix',
        'joint_names': original_names,
        'start': list(plan['start']),
        'goal': [end_goal(suffix)[n] for n in original_names],
        'duration': points[-1]['time'],
        'planning_time': suffix['planning_time'],
        'waypoints': points,
        'splice': {
            'original_prefix_waypoints': index+1,
            'original_total_waypoints': len(plan['waypoints']),
            'anchor_time_s': anchor['time'],
            'original_duration_s': plan['duration'],
            'preserved_time_fraction': anchor['time']/plan['duration'],
            'retiming_performed': False,
        },
    }


class RepairNode(GoalAdapter):
    def __init__(self):
        super().__init__()

    def wait_and_check_state(self, saved):
        for client, label in ((self.valid_client,'state validity'),(self.plan_client,'motion planning')):
            if not client.wait_for_service(timeout_sec=10):
                raise RuntimeError(f'MoveIt {label} service unavailable')
        deadline = time.monotonic()+10
        while self.current is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.current is None:
            raise RuntimeError('No combined 12-joint feedback')
        error = max(abs(self.current[n]-saved[n]) for n in ROBOT_NAMES)
        if error > 0.03:
            raise RuntimeError(f'Robot state changed (max error {error:.4f} rad); regenerate benchmark files')
        if not self.valid(saved):
            raise RuntimeError('Saved start is invalid in current MoveIt scene')
        print(f'Current/saved start error: {error:.6f} rad')
        return saved

    def run_repair(self, args):
        saved_candidate = json.loads((RESULTS/'conflict_candidate.json').read_text())
        baseline_report = json.loads((RESULTS/'goal_adaptation_report.json').read_text())
        if baseline_report.get('status') != 'SAMPLED_COLLISION_FREE':
            raise RuntimeError('Adaptation baseline did not report sampled-collision-free')
        ur5 = load_plan('ur5_conflict_plan.json', NAMES['ur5'])
        original = load_plan('ur7e_conflict_plan.json', NAMES['ur7e'])
        adapted = load_plan('ur7e_adapted_plan.json', NAMES['ur7e'])
        start = self.wait_and_check_state(saved_candidate['start'])
        for robot, plan in (('ur5',ur5),('ur7e',original),('ur7e',adapted)):
            if max(abs(start[n]-v) for n,v in zip(plan['joint_names'],plan['start'])) > 0.03:
                raise RuntimeError(f'{robot} saved plan does not match conflict candidate')
        adapted_goal = end_goal(adapted)
        reported_goal = baseline_report['adapted_ur7e_goal']
        if max(abs(adapted_goal[n]-reported_goal[n]) for n in NAMES['ur7e']) > 0.005:
            raise RuntimeError('Adapted trajectory and adaptation report disagree')
        final = dict(start)
        final.update(end_goal(ur5))
        final.update(adapted_goal)
        if not self.valid(final):
            raise RuntimeError('Adapted combined final goal is invalid')
        original_final = dict(start)
        original_final.update(end_goal(ur5))
        original_final.update(end_goal(original))
        if self.valid(original_final):
            raise RuntimeError('Original final conflict absent; scene may be stale')

        # Locate conflict using the *original* pair, rather than trusting a
        # report generated with a different planning scene or timing.
        original_check = self.check_pair(start,ur5,original,dt=0.05,stop_first=False)
        if not original_check['invalid_samples']:
            raise RuntimeError('Original pair no longer collides at sampled times')
        first_conflict = original_check['first_conflict_time']
        print('\n===== ORIGINAL TRAJECTORY =====')
        print(f'Conflict begins at approximately {first_conflict:.3f} s (0.05 s samples)')
        print(f'Invalid sampled states: {original_check["invalid_samples"]}')
        print(f'UR7e original duration: {original["duration"]:.3f} s')
        print(f'UR7e full-replanning baseline: {adapted["duration"]:.3f} s')

        # Try later anchors first to preserve the largest valid original prefix.
        latest_anchor = first_conflict - args.margin
        indices = [i for i,p in enumerate(original['waypoints'][:-1])
                   if float(p['time']) > 0 and float(p['time']) <= latest_anchor]
        indices.sort(reverse=True)
        if not indices:
            raise RuntimeError('No pre-conflict splice point; decrease margin or regenerate plans')
        # Spread a finite set of anchors across the available prefix.
        if len(indices) > args.anchors:
            indices = [indices[round(j*(len(indices)-1)/(args.anchors-1))]
                       for j in range(args.anchors)] if args.anchors > 1 else [indices[0]]
        indices = list(dict.fromkeys(indices))
        records = []
        selected = None
        search_started = time.monotonic()
        print('\n===== SUFFIX REPAIR SEARCH (PLANNING ONLY) =====')
        for trial,idx in enumerate(indices,1):
            anchor = original['waypoints'][idx]
            t_anchor = float(anchor['time'])
            state = dict(start)
            # MoveIt plans UR7e with UR5 static at its predicted anchor pose.
            # Dynamic interactions must be validated again along the whole pair.
            state.update(self.interpolate(ur5,t_anchor))
            state.update(dict(zip(original['joint_names'],anchor['positions'])))
            entry = {'trial':trial,'prefix_waypoints':idx+1,'anchor_time_s':t_anchor}
            if not self.valid(state):
                entry['result'] = 'invalid_anchor'
                records.append(entry)
                print(f'Trial {trial}: anchor {t_anchor:.2f}s invalid; skipped')
                continue
            plan_start = time.monotonic()
            suffix = self.plan_ur7e(state,adapted_goal)
            entry['planning_wall_s'] = time.monotonic()-plan_start
            if suffix is None:
                entry['result'] = 'rrt_failed'
                records.append(entry)
                print(f'Trial {trial}: anchor {t_anchor:.2f}s RRTConnect failed')
                continue
            combined = composite(original,suffix,idx)
            coarse = self.check_pair(start,ur5,combined,dt=0.05,stop_first=True)
            if coarse['invalid_samples']:
                entry['result'] = 'conflict_at_0.05s'
                records.append(entry)
                print(f'Trial {trial}: anchor {t_anchor:.2f}s conflict remains (0.05s)')
                continue
            fine = self.check_pair(start,ur5,combined,dt=0.01,stop_first=True)
            if fine['invalid_samples']:
                entry['result'] = 'conflict_at_0.01s'
                records.append(entry)
                print(f'Trial {trial}: anchor {t_anchor:.2f}s conflict remains (0.01s)')
                continue
            entry['result'] = 'sampled_pass'
            entry['repaired_duration_s'] = combined['duration']
            records.append(entry)
            # Validate every point at 0.01s for the chosen candidate.
            full = self.check_pair(start,ur5,combined,dt=0.01,stop_first=False)
            if full['invalid_samples']:
                entry['result'] = 'conflict_in_full_check'
                continue
            selected = (combined,entry,full)
            print(f'Trial {trial}: PASS; preserved {idx+1}/{len(original["waypoints"])} original waypoints ({100*combined["splice"]["preserved_time_fraction"]:.1f}% duration)')
            break
        elapsed = time.monotonic()-search_started
        report = {
            'method':'UR7e original-prefix preservation and RRTConnect suffix replacement',
            'planning_only': True, 'execution_performed': False,
            'original_pair_0p05s':original_check,
            'baseline_adapted_duration_s':adapted['duration'],
            'trials':records,
            'search_wall_time_s':elapsed,
            'sampling_interval_s':0.01,
            'critical_limitations':[
                'This is suffix replacement, not isolated local segment repair or reuse of the original suffix.',
                'RRTConnect treats the other arm as static during suffix planning; time-coupled states are checked afterward.',
                'Joint velocity/acceleration continuity at the splice is NOT established; the result MUST be retimed before execution.',
                '0.01-second discrete validity tests do NOT certify continuous-time collision freedom.',
                'Adapted joint goal may not preserve task-space/pose requirements.',
                'Do not send these generated plans directly to trajectory controllers.'
            ]
        }
        if selected is None:
            report['status']='NO_SAMPLED_SAFE_REPAIR_FOUND'
            (RESULTS/'local_repair_report.json').write_text(json.dumps(report,indent=2))
            print(f'\nNo sampled-safe suffix repair found across {len(indices)} anchors.')
            print('No motion commanded. See results/local_repair_report.json')
            return
        plan,entry,validation = selected
        report.update({
            'status':'SAMPLED_COLLISION_FREE_NOT_EXECUTABLE',
            'repaired_plan':'ur7e_local_repair_plan.json',
            'unchanged_ur5_plan':'ur5_conflict_plan.json',
            'selected_anchor_s':entry['anchor_time_s'],
            'original_prefix_waypoints_preserved':entry['prefix_waypoints'],
            'original_waypoints':len(original['waypoints']),
            'preserved_original_time_fraction':plan['splice']['preserved_time_fraction'],
            'repaired_ur7e_duration_s':plan['duration'],
            'joint_space_goal_deviation_rad':math.sqrt(sum((adapted_goal[n]-end_goal(original)[n])**2 for n in NAMES['ur7e'])),
            'shared_trajectory_validation':validation,
        })
        (RESULTS/'ur7e_local_repair_plan.json').write_text(json.dumps(plan,indent=2))
        (RESULTS/'local_repair_report.json').write_text(json.dumps(report,indent=2))
        print('\n===== SUFFIX REPAIR RESULT =====')
        print('Status: SAMPLED_COLLISION_FREE — NOT READY FOR EXECUTION')
        print('UR5 trajectory: unchanged')
        print(f'UR7e preserved original prefix: {entry["prefix_waypoints"]}/{len(original["waypoints"])} waypoints')
        print(f'Preserved original duration: {100*plan["splice"]["preserved_time_fraction"]:.1f}%')
        print(f'UR7e repaired duration: {plan["duration"]:.3f}s (full-replan baseline {adapted["duration"]:.3f}s)')
        print(f'Shared states checked at 0.01s: {validation["samples_checked"]}; invalid: {validation["invalid_samples"]}')
        print('Saved: results/ur7e_local_repair_plan.json and results/local_repair_report.json')
        print('IMPORTANT: Splice needs velocity-continuous retiming and additional collision validation.')
        print('PLANNING ONLY — No robot motion commanded.')


def main():
    parser=argparse.ArgumentParser(description='Plan-only preserved-prefix UR7e RRT suffix repair')
    parser.add_argument('--anchors',type=int,default=8,help='Number of splice points to try (default 8)')
    parser.add_argument('--margin',type=float,default=0.25,help='Seconds before first detected conflict (default 0.25)')
    args=parser.parse_args()
    if not 1 <= args.anchors <= 30 or not 0.05 <= args.margin <= 3:
        parser.error('--anchors must be 1..30 and --margin 0.05..3.0')
    rclpy.init()
    node=RepairNode()
    try:
        node.run_repair(args)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
