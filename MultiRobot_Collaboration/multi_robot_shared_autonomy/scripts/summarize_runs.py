#!/usr/bin/env python3
"""Aggregate run records in multi_robot_shared_autonomy/results/runs/ (no ROS needed).

Every execution of dual_robot_shared_pick_place.py / dual_conflict_local_repair_demo.py
(v2) writes one JSON record there; the demo's --benchmark-trials writes a
*_coordination_benchmark.json.  This prints a before/after style table so
repeated experiments can be compared by profile (legacy vs v2).

Usage:  python3 multi_robot_shared_autonomy/scripts/summarize_runs.py [--json out.json]
"""
import argparse
import json
import statistics as st
from pathlib import Path

RUNS = Path(__file__).resolve().parents[1] / 'results' / 'runs'


def mean(xs):
    xs = [x for x in xs if x is not None]
    return st.mean(xs) if xs else None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--json', default='')
    args = ap.parse_args()
    runs = [json.loads(p.read_text()) for p in sorted(RUNS.glob('*_conflict_local_repair.json'))]
    runs += [json.loads(p.read_text()) for p in sorted(RUNS.glob('*_dual_pick_place.json'))
             if not (RUNS / p.name.replace('_dual_pick_place', '_conflict_local_repair')).exists()]
    bench = [json.loads(p.read_text()) for p in sorted(RUNS.glob('*_coordination_benchmark.json'))]
    table = {}
    for r in runs:
        prof = r.get('profile', '?')
        s = r['summary']
        row = table.setdefault(prof, {'complete_runs': 0, 'rows': []})
        row['complete_runs'] += 1
        row['rows'].append(s)
    out = {}
    for prof, row in table.items():
        rs = row['rows']
        out[prof] = {
            'complete_experiments': row['complete_runs'],
            'planning_success_rate': mean([x['planning_success_rate'] for x in rs]),
            'failed_ik_requests_per_run': mean([x['failed_ik_requests'] for x in rs]),
            'rrtconnect_failed_attempts_per_run': mean([x['rrtconnect_failed_attempts'] for x in rs]),
            'validation_failed_attempts_per_run': mean([x['validation_failed_attempts'] for x in rs]),
            'mean_planning_time_s': mean([x['mean_planning_time_s'] for x in rs]),
            'mean_path_length_l2_rad': mean([x['mean_path_length_l2_rad'] for x in rs]),
            'single_stage_planned_s': mean([x['single_stage_planned_s'] for x in rs]),
            'single_stage_wall_s': mean([x['single_stage_wall_s'] for x in rs]),
            'real_time_factor': mean([x['mean_real_time_factor'] for x in rs]),
            'max_tracking_error_rad': mean([x['max_tracking_error_rad'] for x in rs]),
        }
    for b in bench:
        for mode, s in b['summary'].items():
            key = 'benchmark_' + ('legacy' if mode == 'legacy' else 'v2')
            agg = out.setdefault(key, {'trials': 0, 'successes': 0, 'makespans': [], 'holds': [],
                                       'rrt_fail': 0, 'ik_fail': 0})
            agg['trials'] += s['trials']; agg['successes'] += s['successes']
            agg['rrt_fail'] += s['rrtconnect_failed_attempts']; agg['ik_fail'] += s['failed_ik_requests']
            if s['mean_coordinated_makespan_s'] is not None:
                agg['makespans'].append(s['mean_coordinated_makespan_s'])
            if s['mean_inserted_hold_s'] is not None:
                agg['holds'].append(s['mean_inserted_hold_s'])
    for k, v in out.items():
        if k.startswith('benchmark_'):
            v['success_rate'] = v['successes'] / v['trials'] if v['trials'] else None
            v['mean_coordinated_makespan_s'] = mean(v.pop('makespans'))
            v['mean_inserted_hold_s'] = mean(v.pop('holds'))
    if not out:
        print(f'No run records in {RUNS}. Run the experiment (v2 writes one record per run).')
        return
    keys = sorted({k for v in out.values() for k in v})
    w = max(len(k) for k in keys)
    print(f'{"metric":<{w}}  ' + '  '.join(f'{p:>18}' for p in out))
    for k in keys:
        vals = []
        for p in out:
            x = out[p].get(k)
            vals.append(f'{x:>18.3f}' if isinstance(x, float) else f'{str(x if x is not None else "-"):>18}')
        print(f'{k:<{w}}  ' + '  '.join(vals))
    if args.json:
        Path(args.json).write_text(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
