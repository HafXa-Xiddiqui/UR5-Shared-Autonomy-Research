"""Offline tests for coordination_utils (no ROS / MoveIt / Gazebo needed).

Run:  python3 -m pytest -q multi_robot_shared_autonomy/tests
"""
import math
import random
import sys
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
CONFIG = Path(__file__).resolve().parents[1] / 'config'
sys.path.insert(0, str(SCRIPTS))
import coordination_utils as cu  # noqa: E402

UR7E = [f'ur7e_{j}' for j in ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                               'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')]


def test_limits_from_project_urdf():
    lim = cu.load_joint_limits(CONFIG / 'dual_robot.urdf', UR7E)
    assert lim['ur7e_elbow_joint'] == pytest.approx((-math.pi, math.pi))
    assert lim['ur7e_wrist_3_joint'] == pytest.approx((-2 * math.pi, 2 * math.pi))


def test_nearest_equivalent_keeps_pose_and_limits():
    # wrist_3 = 6.26 from the old nominal goal is the same pose as -0.02
    assert cu.nearest_equivalent(6.26, 0.14, -2 * math.pi, 2 * math.pi) == pytest.approx(6.26 - 2 * math.pi)
    # elbow limited to +-pi: cannot wrap -1.40 to +4.88
    assert cu.nearest_equivalent(-1.40, 1.8, -math.pi, math.pi) == pytest.approx(-1.40)
    v = cu.nearest_equivalent(-4.71, -1.0, -2 * math.pi, 2 * math.pi)
    assert v == pytest.approx(-4.71 + 2 * math.pi)  # 1.57: still a *different* pose from -1.57
    for _ in range(200):
        x = random.uniform(-6.2, 6.2); ref = random.uniform(-6.2, 6.2)
        y = cu.nearest_equivalent(x, ref, -2 * math.pi, 2 * math.pi)
        assert abs(((y - x) / (2 * math.pi)) - round((y - x) / (2 * math.pi))) < 1e-9
        assert -2 * math.pi - 1e-9 <= y <= 2 * math.pi + 1e-9
        assert abs(y - ref) <= abs(x - ref) + 1e-9


def test_branch_selection_prefers_nearby_solution():
    lim = {n: (-2 * math.pi, 2 * math.pi) for n in UR7E}
    lim['ur7e_elbow_joint'] = (-math.pi, math.pi)
    start = dict(zip(UR7E, [0.14, -1.59, 1.80, -1.78, -1.57, 0.14]))
    far = dict(zip(UR7E, [-3.17, -1.90, -1.40, -1.42, -4.71, 6.26]))   # old nominal goal
    near = dict(zip(UR7E, [-0.45, -1.24, 1.40, -1.72, -1.57, -0.45]))  # same branch
    sols = [cu.normalize_solution(s, start, lim) for s in (far, near, dict(near))]
    ranked = cu.rank_ik_solutions(sols, start, UR7E)
    assert len(ranked) == 2
    assert ranked[0]['ur7e_elbow_joint'] == pytest.approx(1.40)
    assert cu.joint_l2(ranked[0], start, UR7E) < 1.1 < cu.joint_l2(ranked[1], start, UR7E)


def test_seeds_are_reproducible_and_within_limits():
    lim = {n: (-1.0, 1.0) for n in UR7E}
    start = {n: 0.9 for n in UR7E}
    a = cu.seed_states(start, UR7E, [0] * 6, lim, 6, random.Random(7))
    b = cu.seed_states(start, UR7E, [0] * 6, lim, 6, random.Random(7))
    assert a == b and len(a) == 6 and a[0] == start
    assert all(-1 <= s[n] <= 1 for s in a for n in UR7E)


def test_classification():
    assert cu.classify_moveit_code(1) is None
    assert cu.classify_moveit_code(99999) == cu.PLANNER_SEARCH
    assert cu.classify_moveit_code(-1) == cu.PLANNER_SEARCH
    assert cu.classify_moveit_code(-6) == cu.PLANNER_TIMEOUT
    assert cu.classify_moveit_code(-10) == cu.START_INVALID
    assert cu.classify_moveit_code(-12) == cu.GOAL_INVALID
    assert cu.classify_moveit_code(-31) == cu.NO_IK
    assert cu.START_INVALID not in cu.RETRYABLE and cu.PLANNER_SEARCH in cu.RETRYABLE


def test_retry_schedule_bounded():
    assert cu.retry_schedule(3, 2) == [(0, 5.0), (0, 10.0), (1, 15.0)]
    assert cu.retry_schedule(3, 1) == [(0, 5.0), (0, 10.0), (0, 15.0)]
    assert cu.retry_schedule(1, 3) == [(0, 5.0)]


def _plan(times, qs):
    return {'points': [{'time': t, 'positions': list(q)} for t, q in zip(times, qs)]}


def test_sample_count_scales_with_speed():
    slow = _plan([0, 10], [[0] * 6, [1] * 6])
    fast = _plan([0, 1], [[0] * 6, [1] * 6])
    _, n_slow = cu.combined_sample_count({'a': slow, 'b': slow}, {'a': 0, 'b': 0}, 1, .025, .01, .15)
    _, n_fast = cu.combined_sample_count({'a': fast, 'b': fast}, {'a': 0, 'b': 0}, 1, .025, .01, .15)
    # time step alone gives ~410 samples for slow; joint step 0.01 rad -> >=100 per rad for fast
    assert n_slow >= 400
    assert n_fast >= 100  # would be only ~50 with dt=.025 alone


def test_trajectory_metrics_and_breakdown():
    p = _plan([0, 1, 2, 3], [[0] * 6, [1] + [0] * 5, [1] + [0] * 5, [1, 1] + [0] * 4])
    m = cu.trajectory_metrics(p, scale=2.0)
    assert m['duration_s'] == pytest.approx(6.0)
    assert m['hold_s'] == pytest.approx(2.0) and m['moving_s'] == pytest.approx(4.0)
    assert m['path_length_l2_rad'] == pytest.approx(2.0) and m['interior_stops'] == 1  # the hold
    b = cu.schedule_breakdown({'ur5': p, 'ur7e': p}, {'ur5': 3.0, 'ur7e': 0.0}, 2.0)
    assert b['total_s'] == pytest.approx(9.0)
    assert b['ur7e']['idle_after_finish_s'] == pytest.approx(3.0)


@pytest.mark.parametrize('threshold', [0.0, 0.3, 2.2, 7.9, 19.0, 33.7])
def test_min_hold_finds_threshold(threshold):
    calls = []

    def safe(h):
        calls.append(h)
        return h >= threshold

    h, log = cu.find_min_hold(safe, 0.0, 40.0, tol=0.5)
    assert h is not None and threshold <= h <= threshold + 0.5 + 1e-9
    assert len(log) <= 12


def test_min_hold_none_when_unsafe():
    h, log = cu.find_min_hold(lambda h: False, 0.3, 40.0)
    assert h is None and len(log) <= 12


def test_gz_text():
    t = cu.gz_pose_vector_text([('box_1', (1, 2, 3), (0, 0, 0, 1)), ('box_4', (0, 0, 1), (0, 0, 0, 1))])
    assert t.count('pose: {name:') == 2 and '"box_4"' in t
