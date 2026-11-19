"""Additional conservative acceptance criteria for v1.8 optimization.

MoveIt original-scene collision validity, TCP upper-workspace checks, the
unchanged original eligibility gates and status checks are ALWAYS required.
The distances here are FK *point-origin proxies*, NOT robot-body clearances.

Unlike v1.7, which rejected any proposal with a >2 mm loss from the original
proxy clearance or >5 mm reduction in early gain, this policy permits spending
some of the original extra clearance. This is deliberately MOCK ONLY.
"""
from .clearance import (MIN_PATH_POINT_PROXY_M,
                        MIN_EARLY_POINT_PROXY_M)

# Allow up to 35% reduction from the *original selected path's* FK-origin
# point proxy. For baselines already >= 7 cm, never optimize below 7 cm.
# If the original eligible path is below 7 cm, allow NO further reduction
# (and always preserve that original path as fallback).
# These are heuristic evaluation guardrails, NOT safety-rated separation.
MIN_BASELINE_RETAIN_FRACTION = 0.65
MIN_OPTIMIZED_PROXY_M = 0.070


def optimization_proxy_floors(baseline):
    """Minimum permitted FK *point-origin* distances for optimized paths."""
    whole = max(MIN_PATH_POINT_PROXY_M,
                min(MIN_OPTIMIZED_PROXY_M, baseline.min_point_proxy_m),
                baseline.min_point_proxy_m * MIN_BASELINE_RETAIN_FRACTION)
    early = max(MIN_EARLY_POINT_PROXY_M,
                min(MIN_OPTIMIZED_PROXY_M, baseline.early_min_point_proxy_m),
                baseline.early_min_point_proxy_m * MIN_BASELINE_RETAIN_FRACTION)
    return whole, early


def optimization_relative_reasons(baseline, candidate):
    """Extra v1.8 checks; call *after* eligibility_reasons and MoveIt checks.

    Early escape gain must satisfy the original absolute minimum (5 mm) and
    maximum initial dip (7.5 mm), both checked by eligibility_reasons.
    Do NOT compare early gain with the unshortened baseline: the first 20%
    of a shorter path is a different absolute arc length and cannot be
    compared meaningfully to the baseline's first 20%.
    """
    whole, early = optimization_proxy_floors(baseline)
    reasons = []
    if candidate.min_point_proxy_m + 1e-10 < whole:
        reasons.append(f'whole-path FK proxy {100*candidate.min_point_proxy_m:.1f}cm '
                       f'below bounded floor {100*whole:.1f}cm')
    if candidate.early_min_point_proxy_m + 1e-10 < early:
        reasons.append(f'early FK proxy {100*candidate.early_min_point_proxy_m:.1f}cm '
                       f'below bounded floor {100*early:.1f}cm')
    return reasons
