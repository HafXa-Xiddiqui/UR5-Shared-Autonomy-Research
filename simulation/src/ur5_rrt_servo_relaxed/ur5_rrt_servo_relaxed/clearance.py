"""Offline FK-origin clearance *heuristics* for mock-only RRT-Connect ranking.

Never edit live MoveIt geometry here. The estimates are distances from selected
link-frame ORIGINS to an obstacle, not exact robot-body distances. PlanningScene
state validity, live Servo collision checks, and fail-closed recovery remain
mandatory. This code is not a real-robot safety mechanism.
"""
from dataclasses import dataclass
import math

# Empirical mock-only *heuristic* thresholds, NOT physical safety distances.
MIN_START_POINT_PROXY_M = .035
MIN_EARLY_POINT_PROXY_M = .025
MIN_PATH_POINT_PROXY_M = .050
MIN_EARLY_GAIN_M = .005          # early (first 20%) net motion away from box
MAX_EARLY_DIP_M = .0075         # reject an initial approach > 7.5 mm
MAX_PATH_LENGTH_RATIO = 4.0     # v1.4.1's 3x excluded logged safer 3.49x detour
MAX_ABSOLUTE_PATH_LENGTH_RAD = 6.5
# Balanced planning preferences apply ONLY to candidates which pass all existing
# collision, workspace, early escape, minimum proxy, and detour checks.
# FK origin-to-box distance is a proxy, NOT a physical robot-body safety margin.
PREFERRED_POINT_PROXY_M = .12      # soft preference, not a safety clearance
LENGTH_WEIGHT = .65
CLEARANCE_WEIGHT = .27
TURN_WEIGHT = .08


def normalized_sample_positions(n, start=0.0):
    if n < 2 or not 0 <= start < 1:
        raise ValueError('invalid normalized sample range')
    return tuple(start + (1 - start) * i / (n - 1) for i in range(n))


def box_point_distance(point, center, size):
    """Nonnegative distance between a point and an axis-aligned box (metres)."""
    if size <= 0 or len(point) != 3 or len(center) != 3:
        raise ValueError('invalid cube')
    half = size / 2.0
    return math.sqrt(sum(max(abs(float(x) - float(c)) - half, 0.0)**2
                         for x, c in zip(point, center)))


def path_diversity(path_a, path_b, threshold=0.025):
    from .path import distance
    return max(distance(path_a.at(path_a.length * f), path_b.at(path_b.length * f))
               for f in normalized_sample_positions(11)) >= threshold


@dataclass(frozen=True)
class ClearanceResult:
    path: object
    min_point_proxy_m: float
    low20_point_proxy_m: float
    early_mean_point_proxy_m: float
    start_point_proxy_m: float
    early_gain_m: float
    score_m: float
    early_min_point_proxy_m: float
    early_dip_m: float

    def describe(self):
        return (f'min-point-proxy={self.min_point_proxy_m * 100:.1f}cm, '
                f'low20={self.low20_point_proxy_m * 100:.1f}cm, '
                f'early-mean={self.early_mean_point_proxy_m * 100:.1f}cm, '
                f'initial={self.start_point_proxy_m * 100:.1f}cm, '
                f'early-min={self.early_min_point_proxy_m * 100:.1f}cm, '
                f'early-dip={self.early_dip_m * 100:+.1f}cm, '
                f'early-gain={self.early_gain_m * 100:+.1f}cm')


def score_clearance(path, distances):
    """Score the WHOLE path, including exact start and the first 20%.

    `distances` = minimum distance from selected FK link-frame origins to the
    ORIGINAL obstacle at 41 equally spaced arc fractions, not body clearance.
    """
    if len(distances) < 11 or any(not math.isfinite(d) or d < 0 for d in distances):
        raise ValueError('invalid entire-path FK distance samples')
    n = len(distances)
    low = sorted(distances)[:max(3, math.ceil(n * .20))]
    early = distances[:max(3, math.ceil(n * .20))]
    early_gain = early[-1] - early[0]
    early_min = min(early)
    early_dip = max(0.0, early[0] - early_min)
    low_avg = sum(low) / len(low)
    early_mean = sum(early) / len(early)
    min_d = min(distances)
    # Diagnostic score only. v1.6 selection uses this as a diagnostic only.
    score = (.45 * low_avg + .20 * min_d + .20 * early_mean
             + .15 * max(0.0, early_gain))
    return ClearanceResult(path, min_d, low_avg, early_mean, distances[0],
                           early_gain, score, early_min, early_dip)


def clearance_escape_reasons(result):
    """Absolute FK-point proxy and initial-escape guards, excluding detour ratio.

    These are only offline heuristics, NEVER physical body-clearance guarantees.
    Keep all thresholds unchanged: this patch fixes only the length reference.
    """
    issues = []
    if result.start_point_proxy_m < MIN_START_POINT_PROXY_M:
        issues.append('starting FK-origin proxy below threshold')
    if result.early_min_point_proxy_m < MIN_EARLY_POINT_PROXY_M:
        issues.append('first-20%-path FK-origin proxy below threshold')
    if result.min_point_proxy_m < MIN_PATH_POINT_PROXY_M:
        issues.append('whole-path FK-origin proxy below threshold')
    if result.early_dip_m > MAX_EARLY_DIP_M:
        issues.append('initial path approaches obstacle too much')
    if result.early_gain_m < MIN_EARLY_GAIN_M:
        issues.append('first 20% does not move away from obstacle')
    if result.path.length > MAX_ABSOLUTE_PATH_LENGTH_RAD:
        issues.append('detour exceeds mock-only absolute path-length cap')
    return issues


def clearance_qualified_reference_length(results):
    """Shortest route passing absolute clearance and escape checks.

    Previously we compared every route against the shortest *generated* path,
    even when that route approached the obstacle and was rejected. This could
    incorrectly disqualify all otherwise acceptable recovery routes. Never
    shorten the reference using an ineligible route.
    """
    if not results:
        raise ValueError('No candidate results')
    qualified = [r.path.length for r in results
                 if not clearance_escape_reasons(r)]
    if qualified:
        return min(qualified)
    # Fail-closed: no geometrically qualified candidates, so none may win.
    return min(r.path.length for r in results)


def eligibility_reasons(result, shortest_length):
    """Absolute geometry guards + relative efficiency cap using a qualified ref.

    Caller MUST pass `clearance_qualified_reference_length(results)` when
    comparing several candidates. The independent absolute 6.5rad limit holds.
    """
    issues = clearance_escape_reasons(result)
    if result.path.length > shortest_length * MAX_PATH_LENGTH_RATIO:
        issues.append('detour exceeds mock-only relative path-length cap')
    return issues


def turning_score(path, sample_count=51):
    """Normalized turning of a joint-space polyline sampled by arc length.

    A planning-quality heuristic only: not jerk, execution smoothness, or
    time-parameterized acceleration. Sampling avoids waypoint-count bias.
    """
    if sample_count < 5:
        raise ValueError('Too few samples for joint-path turning')
    points = [path.at(path.length*f) for f in normalized_sample_positions(sample_count)]
    vectors = [tuple(bi-ai for ai,bi in zip(a,b)) for a,b in zip(points,points[1:])]
    nonzero=[]
    for v in vectors:
        norm=math.sqrt(sum(x*x for x in v))
        if norm>1e-7:
            nonzero.append(tuple(x/norm for x in v))
    if len(nonzero)<2:
        return 0.0
    total=0.0
    for a,b in zip(nonzero,nonzero[1:]):
        dot=max(-1.0,min(1.0,sum(x*y for x,y in zip(a,b))))
        total+=math.acos(dot)
    # Saturating penalty: six 180-degree-equivalent turns -> full penalty.
    return min(1.0,total/(6*math.pi))


def balanced_cost(result, shortest_eligible):
    """Soft cost AFTER unchanged eligibility gates (smaller is better).

    Normalize length against the shortest eligible path, so rejected very short
    paths cannot accidentally distort the preference. A longer route can win
    when the short route barely clears the FK-point proxy threshold. Neither
    the preferred margin nor this score replaces full robot collision checks.
    """
    if shortest_eligible<=0 or not math.isfinite(shortest_eligible):
        raise ValueError('Invalid shortest eligible length')
    length_ratio=result.path.length/shortest_eligible
    proxy_deficit=max(0.0,(PREFERRED_POINT_PROXY_M-result.min_point_proxy_m)
                      /max(1e-8,PREFERRED_POINT_PROXY_M-MIN_PATH_POINT_PROXY_M))
    proxy_deficit=min(1.0,proxy_deficit)
    turns=turning_score(result.path)
    cost=(LENGTH_WEIGHT*length_ratio + CLEARANCE_WEIGHT*proxy_deficit
          + TURN_WEIGHT*turns)
    return cost,length_ratio,proxy_deficit,turns


def pick_best(results):
    """Choose a balanced route among ONLY the unchanged eligible candidates.

    1. All existing min-proxy, early-escape and max-detour gates are mandatory.
    2. Compare joint path length (65%), preferred clearance margin (27%), and
       geometric joint turning (8%). A proxy >=12cm pays zero soft penalty.
    3. Fail closed if no candidate is eligible; Servo retains collision monitor.
    """
    if not results:
        raise ValueError('No clearance candidates available')
    shortest=clearance_qualified_reference_length(results)
    eligible=[r for r in results if not eligibility_reasons(r,shortest)]
    if not eligible:
        raise ValueError('No mock recovery route meets minimum-clearance and early-escape guards; '
                         'robot remains stopped. Do not force a short/near-obstacle route.')
    shortest_eligible=min(r.path.length for r in eligible)
    selected=min(eligible, key=lambda r:(balanced_cost(r,shortest_eligible)[0],
                                         r.path.length, -r.min_point_proxy_m))
    return selected.path,selected
