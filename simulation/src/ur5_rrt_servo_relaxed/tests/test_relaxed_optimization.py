"""v1.8 bounded-allowance tests (offline, no ROS required)."""
from dataclasses import replace
import pytest
from ur5_rrt_servo_relaxed.clearance import (score_clearance, eligibility_reasons,
    MIN_PATH_POINT_PROXY_M, MIN_EARLY_POINT_PROXY_M, MAX_EARLY_DIP_M, MIN_EARLY_GAIN_M)
from ur5_rrt_servo_relaxed.optimization_policy import (
    optimization_proxy_floors, optimization_relative_reasons,
    MIN_BASELINE_RETAIN_FRACTION, MIN_OPTIMIZED_PROXY_M)
from ur5_rrt_servo_relaxed.path import JointPath

N=('a','b','c','d','e','f')
def make_path(length):
    return JointPath([(0.,)*6,(length,0,0,0,0,0)],N,N)

def sample_result(length=3.0, minimum=.131, early_min=.147, gain=.35, dip=0.):
    """Build a realistic ClearanceResult with controlled 41-sample metrics."""
    from ur5_rrt_servo_relaxed.clearance import ClearanceResult
    return ClearanceResult(make_path(length), minimum, minimum+.02,
                           early_min+gain/2, early_min, gain,
                           .2, early_min, dip)


def test_moderate_proxy_loss_passes_even_when_first20_gain_differs():
    baseline=sample_result(5.141,.131,.147,.354)
    shorter=sample_result(2.743,.105,.112,.018)
    assert not eligibility_reasons(shorter,1.1)
    assert not optimization_relative_reasons(baseline,shorter)
    # Previously v1.7 would have rejected BOTH reduced clearance and gain.
    assert baseline.min_point_proxy_m-shorter.min_point_proxy_m > .002
    assert baseline.early_gain_m-shorter.early_gain_m > .005


def test_too_much_proxy_loss_still_fails():
    baseline=sample_result(5.141,.131,.147,.354)
    shorter=sample_result(2.743,.075,.085,.018)
    assert not eligibility_reasons(shorter,1.1)
    reasons=optimization_relative_reasons(baseline,shorter)
    assert len(reasons)==2


def test_always_at_least_7cm_heuristic_floor():
    baseline=sample_result(3.,.09,.09,.02)
    shorter=sample_result(2.5,.069,.069,.015)
    assert len(optimization_relative_reasons(baseline,shorter))==2
    floors=optimization_proxy_floors(baseline)
    assert floors[0]>=.070 and floors[1]>=.070


def test_old_collision_independent_hard_gates_unchanged():
    baseline=sample_result(5.141,.131,.147,.354)
    assert MIN_PATH_POINT_PROXY_M==.050
    assert MIN_EARLY_POINT_PROXY_M==.025
    assert MAX_EARLY_DIP_M==.0075
    assert MIN_EARLY_GAIN_M==.005
    for candidate in (
        sample_result(2.8,.049,.11,.03),
        sample_result(2.8,.11,.11,.004),
        sample_result(2.8,.11,.11,.015,.009),
    ):
        assert eligibility_reasons(candidate,1.0)


def test_original_route_is_always_within_own_relative_budgets():
    original=sample_result(3.1,.14,.16,.025)
    assert not optimization_relative_reasons(original,original)


def test_policy_ratio_and_floor():
    baseline=sample_result(3.,.131,.147,.354)
    a,b=optimization_proxy_floors(baseline)
    assert abs(a-.131*.65)<1e-9
    assert abs(b-.147*.65)<1e-9


def test_valid_original_below_7cm_does_not_fail_fallback():
    baseline=sample_result(3.,.060,.060,.025)
    assert not eligibility_reasons(baseline,1.0)
    assert not optimization_relative_reasons(baseline,baseline)
    worse=sample_result(2.5,.059,.059,.025)
    assert optimization_relative_reasons(baseline,worse)
