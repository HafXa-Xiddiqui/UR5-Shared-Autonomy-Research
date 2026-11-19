"""PLANNING-ONLY replay of the post-stop replanning problem.  NEVER SENDS MOTION.

Re-creates the planning problem of a real run (measured stopped joints,
original goal, unchanged virtual box) in the live MoveIt planning scene and
runs the exact post-stop search of runner.py N times, with and without the
v0.2 optimization, so success rate, path lengths and the category of every
rejection can be compared before any new hardware motion.

Sources for the planning problem:
  --record FILE   a record written by run_original_sim_real after the stop
                  (exact measured stopped configuration)  [preferred]
  --reconstruct   re-derive goal and virtual box from the original start the
                  same way the runner does, and use the PREDICTED stop at
                  --stop-fraction of the original path (approximate)

Works with the real driver running (no trajectory is ever sent) or with the
mock driver.  The virtual box is inserted for the duration of the check and
removed afterwards; it is visible in RViz like in the real experiment.
"""
import argparse
import json
import math
import statistics
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import rclpy

from .logic import JOINTS, sample_at_fraction
from .scenario import RealReactive, VIRTUAL_BOX
from .runner import (OriginalSimRealRunner, STOP_TRIGGER, MAX_REPLAN_ATTEMPTS,
                     _utc_stamp, _jsonable_states)

DEFAULT_OUT_DIR = Path.home() / 'ur5_reactive_ws' / 'replan_offline'


def _joints(raw, what):
    if isinstance(raw, dict):
        if set(raw) != set(JOINTS):
            raise RuntimeError(f'{what}: wrong joint names')
        q = {n: float(raw[n]) for n in JOINTS}
    else:
        raise RuntimeError(f'{what}: expected a joint dictionary')
    if not all(math.isfinite(v) for v in q.values()):
        raise RuntimeError(f'{what}: non-finite value')
    return q


class OfflineReplanner(OriginalSimRealRunner):
    """Runner subclass with every motion path disabled."""

    def __init__(self):
        RealReactive.__init__(self)  # skip the runner's "EXECUTION ENABLED" banner
        self.extended_preview = True
        self.optimize_replans = True
        self.get_logger().warn('PLANNING ONLY: replan_offline never sends a trajectory to any controller.')

    def _send(self, traj):
        raise RuntimeError('replan_offline never sends motion')

    def _move_to(self, *a, **k):
        raise RuntimeError('replan_offline never sends motion')

    def _cancel_mid_motion(self, *a, **k):
        raise RuntimeError('replan_offline never sends motion')

    def experiment(self, args):
        raise RuntimeError('replan_offline has no hardware experiment')

    def _load_problem(self, args):
        if args.record:
            rec = json.loads(Path(args.record).expanduser().read_text())
            if rec.get('schema') != 'ur5_replan_record_v1':
                raise RuntimeError('Not a ur5_replan_record_v1 file')
            stopped = _joints(rec['stopped'], 'stopped')
            goal = _joints(rec['goal'], 'goal')
            b = rec['blocker']
            blocker = dict(center_m=[float(x) for x in b['center_m']], size_m=float(b['size_m']),
                           link=b.get('link'), lookahead_fraction=b.get('lookahead_fraction'))
            original = [dict(zip(rec['joints'], s)) for s in rec.get('original_path_states', [])]
            self.get_logger().info(f'RECORD {args.record}: goal #{rec.get("goal_index")}, '
                                   f'stop progress {rec.get("stop_progress", float("nan")):.1%}, '
                                   f'box {blocker["size_m"]*100:.1f}cm at {blocker["link"]} '
                                   f'{blocker["lookahead_fraction"]}')
            return dict(source='record', record=str(args.record), stopped=stopped, goal=goal,
                        blocker=blocker, original=original, goal_index=rec.get('goal_index'))
        name, sim_start = self.choose_original_start(args.start)
        idx, goal, _traj, states, blocker = self._search_goal_and_blocker(sim_start)
        stopped = sample_at_fraction(states, args.stop_fraction)
        self.get_logger().warn(f'RECONSTRUCTED problem: start={name}, goal #{idx}, PREDICTED stop at '
                               f'{args.stop_fraction:.0%} (a real stop differs slightly; prefer --record)')
        return dict(source='reconstruct', start=name, simulation_start=sim_start, stopped=stopped,
                    goal=goal, blocker=blocker, original=states, goal_index=idx,
                    stop_fraction=args.stop_fraction)

    def run(self, args):
        self.min_z = args.min_z
        self.wait_extended_services()
        self.spin(1.0)
        if VIRTUAL_BOX in self.objects():
            raise RuntimeError('Stale virtual box in planning scene; clear it after review, then rerun.')
        problem = self._load_problem(args)
        stopped, goal, blocker = problem['stopped'], problem['goal'], problem['blocker']
        self.virtual_box(blocker['center_m'], blocker['size_m'])
        if not self.is_valid(stopped) or not self.is_valid(goal):
            raise RuntimeError('Stopped state or goal collides with the virtual box; problem invalid')
        if problem['original'] and all(self.is_valid(q) for q in problem['original'][len(problem['original'])//3:]):
            raise RuntimeError('Virtual box does not block the original path; problem differs from the experiment')

        def offline_guard():
            if not self.is_valid(stopped) or not self.is_valid(goal):
                raise RuntimeError('Planning scene changed during the check')

        modes = {'both': ('baseline', 'optimized'), 'baseline': ('baseline',),
                 'optimized': ('optimized',)}[args.mode]
        runs, best = [], None
        for trial in range(1, args.trials + 1):
            for mode in modes:
                t0 = time.monotonic()
                selected, report = self._replan_search(
                    stopped, goal, blocker, guard=offline_guard, optimize=(mode == 'optimized'),
                    max_attempts=args.max_attempts, label=f'OFFLINE {mode} {trial}/{args.trials}')
                if not args.keep_attempt_logs:
                    report.pop('attempts_log', None)
                runs.append(dict(trial=trial, mode=mode, success=selected is not None,
                                 seconds=time.monotonic() - t0, report=report))
                if selected is not None and (best is None or selected['length'] < best['length']):
                    best = selected
        summary = {}
        for mode in modes:
            rs = [r for r in runs if r['mode'] == mode]
            ok = [r for r in rs if r['success']]
            lengths = [r['report']['selected']['length'] for r in ok]
            durations = [r['report']['selected']['duration'] for r in ok]
            tally = Counter()
            for r in rs:
                tally.update(r['report']['tally'])
            summary[mode] = dict(
                trials=len(rs), successes=len(ok),
                selected_length_median=statistics.median(lengths) if lengths else None,
                selected_length_max=max(lengths) if lengths else None,
                selected_duration_median=statistics.median(durations) if durations else None,
                attempts_median=statistics.median(r['report']['attempts'] for r in rs),
                seconds_median=statistics.median(r['seconds'] for r in rs),
                rejection_tally=dict(sorted(tally.items())))
            self.get_logger().info(
                f'OFFLINE SUMMARY [{mode}]: {len(ok)}/{len(rs)} trials found an acceptable path; '
                f'median selected length={summary[mode]["selected_length_median"]}; '
                f'median attempts={summary[mode]["attempts_median"]}; tally={dict(sorted(tally.items()))}')
        out = Path(args.out).expanduser() if args.out else DEFAULT_OUT_DIR / f'offline_{_utc_stamp()}.json'
        out.parent.mkdir(parents=True, exist_ok=True)
        problem_out = {k: v for k, v in problem.items() if k != 'original'}
        out.write_text(json.dumps(dict(schema='ur5_replan_offline_v1',
                                       created_utc=datetime.now(timezone.utc).isoformat(),
                                       problem=problem_out, summary=summary, runs=runs,
                                       note='PLANNING ONLY. No motion was sent.'), indent=1) + '\n')
        self.get_logger().info(f'Offline report written: {out}')
        if problem['source'] == 'reconstruct' and args.save_record:
            rec = dict(schema='ur5_replan_record_v1', created_utc=datetime.now(timezone.utc).isoformat(),
                       goal_index=problem['goal_index'], goal=goal, blocker=blocker, stopped=stopped,
                       stop_progress=problem['stop_fraction'], simulation_start=problem['simulation_start'],
                       original_path_states=_jsonable_states(problem['original']), joints=list(JOINTS),
                       warning='RECONSTRUCTED (predicted stop). Planning-only diagnostic record.')
            p = Path(args.save_record).expanduser()
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(json.dumps(rec, indent=1) + '\n')
            self.get_logger().info(f'Reconstructed problem saved for repeatable checks: {p}')
        if best is not None and args.publish:
            self.publish_plan(best['trajectory'], stopped)
            self.get_logger().info(f'Shortest accepted path ({best["length"]:.2f}rad, '
                                   f'{"optimized" if best["optimized"] else "unmodified"}) published to '
                                   '/display_planned_path for RViz review. NOT a motion authorization.')
            if args.hold_s > 0:
                self.get_logger().info(f'Holding virtual box in the scene for {args.hold_s:.0f}s for RViz review')
                self.spin(args.hold_s)


def main():
    parser = argparse.ArgumentParser(description='PLANNING-ONLY post-stop replan check (never moves the robot)')
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument('--record', help='ur5_replan_record_v1 JSON written by run_original_sim_real')
    src.add_argument('--reconstruct', action='store_true',
                     help='derive goal/box from the original start; predicted stop')
    parser.add_argument('--start', choices=('bent-sim', 'real-snapshot'), default='bent-sim')
    parser.add_argument('--stop-fraction', type=float, default=STOP_TRIGGER)
    parser.add_argument('--trials', type=int, default=5)
    parser.add_argument('--mode', choices=('both', 'baseline', 'optimized'), default='both')
    parser.add_argument('--max-attempts', type=int, default=MAX_REPLAN_ATTEMPTS)
    parser.add_argument('--min-z', type=float, default=0.)
    parser.add_argument('--out', default='')
    parser.add_argument('--save-record', default='', help='with --reconstruct: save the problem as a record')
    parser.add_argument('--keep-attempt-logs', action='store_true')
    parser.add_argument('--no-publish', dest='publish', action='store_false')
    parser.add_argument('--hold-s', type=float, default=0.0,
                        help='keep the box in the scene this long after publishing (RViz review)')
    args = parser.parse_args()
    if not 1 <= args.trials <= 200 or not 1 <= args.max_attempts <= 100:
        raise SystemExit('--trials must be 1..200 and --max-attempts 1..100')
    if not .15 <= args.stop_fraction <= .45:
        raise SystemExit('--stop-fraction must be within the runner\'s accepted stop range 0.15..0.45')
    if not 0 <= args.min_z <= 1.2:
        raise SystemExit('Invalid --min-z')
    rclpy.init()
    node = OfflineReplanner()
    failed = False
    try:
        node.run(args)
    except (Exception, KeyboardInterrupt) as err:
        node.get_logger().error(f'OFFLINE CHECK STOPPED: {type(err).__name__}: {err}')
        failed = True
    finally:
        if node.virtual_inserted:
            try:
                node.virtual_box(None)
            except Exception as e:
                node.get_logger().error(f'Could not remove virtual scene object: {e}')
                failed = True
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
