"""ROS-free post-processing for POST-STOP replanning on the real UR5.

Everything in this module only PROPOSES geometry or timing.  Nothing here
accepts a path for execution.  The runner accepts a proposal only after:

  * MoveIt /check_state_validity on densely sampled states (unchanged scene,
    unchanged virtual box, real robot model),
  * the unchanged ur5_real_return_start timing checks,
  * the unchanged upper-TCP workspace check,
  * the unchanged length / ratio / duration gates, and
  * the unchanged FK-origin proxy and early-escape gates.

Path-length metric: L1 joint-space length (sum of absolute joint changes),
identical to logic.length() and to MoveIt/OMPL's JointModelGroup::distance
with unit distance factors.  UR5 joints are bounded revolute joints in the
UR description (+-2pi, elbow +-pi), not continuous joints, so NO angle
wrapping is applied anywhere: q and q+2pi are different robot configurations.

Note on L1: the L1 length of a polyline equals the sum over joints of each
joint's total travel.  Shortcutting can only shorten L1 by removing joint
reversals (a joint moving out and back).  Cutting a corner where every joint
is monotonic leaves L1 unchanged, but still reduces the number of stops and
the duration under the time law below, which is why proposals are compared
on (L1, duration) rather than L1 alone.
"""
import math

from .logic import JOINTS, segment_length, length

# Copied verbatim from simulation/.../optimization.py (SHORTCUT_ARCS).
SIM_SHORTCUT_ARCS = (
    (.20, .90), (.25, .80), (.30, .95), (.35, .85),
    (.20, .65), (.40, .95), (.30, .72), (.55, .95),
)
# The simulation preserved the first 20% of the route.  On hardware the same
# idea is tried with a few prefix sizes; the unchanged early-escape gates are
# evaluated on the FINAL path, so the prefix size is a proposal knob only.
DEFAULT_PROTECT_FRACTIONS = (0.20, 0.10, 0.30)

# Vertex reduction may move the path by at most this much (rad, any joint)
# before the chord is collision checked.  Removes the hundreds of TOTG
# waypoints so the time law below does not stop at every one of them.
VERTEX_REDUCTION_TOL_RAD = 0.010

# Time law limits.  ur5_real_return_start.check_return_trajectory_timing()
# enforces 0.03 rad/s chord rate, 0.04 rad/s waypoint speed, 0.12 rad/s^2.
# Use margins under each.
TIME_LAW_VMAX = 0.028
TIME_LAW_AMAX = 0.08
TIME_LAW_DT = 0.05

# Simulation optimization_policy.py constants (bounded FK-origin proxy floors).
SIM_MIN_BASELINE_RETAIN_FRACTION = 0.65
SIM_MIN_OPTIMIZED_PROXY_M = 0.070
# Hardware deviation: cap the relative term at the ranking's preferred proxy
# (0.12 m).  The sim's uncapped 65%-of-baseline term would force a 6 rad
# detour that happens to stay 30 cm away to remain >=19.5 cm away after
# shortening, i.e. it would forbid exactly the repair needed here.  Set to
# None to reproduce the simulation policy exactly.
OPT_PROXY_FLOOR_CAP_M = 0.12


class OptimizationBudgetExceeded(RuntimeError):
    """Raised by SegmentChecker when its service-call budget is used up."""


class InputPathInvalid(RuntimeError):
    """A retained piece of the input path failed the (finer) segment check.

    The input was validated by sampling (validate_path, 0.008 rad); a thin
    collision sliver between those samples can still exist.  The proposal is
    abandoned rather than carrying an unverified piece into the output."""


# --------------------------------------------------------------------------
# Basic joint-space helpers (dicts keyed by JOINTS)
# --------------------------------------------------------------------------
def linf(a, b):
    return max(abs(float(a[n]) - float(b[n])) for n in JOINTS)


def l2(a, b):
    return math.sqrt(sum((float(a[n]) - float(b[n])) ** 2 for n in JOINTS))


def lerp(a, b, t):
    return {n: float(a[n]) + float(t) * (float(b[n]) - float(a[n])) for n in JOINTS}


def as_state(q):
    return {n: float(q[n]) for n in JOINTS}


def dedupe(points, eps=1e-9):
    out = []
    for q in points:
        q = as_state(q)
        if not out or linf(out[-1], q) > eps:
            out.append(q)
    return out


def cumulative(points):
    cum = [0.0]
    for a, b in zip(points, points[1:]):
        cum.append(cum[-1] + segment_length(a, b))
    return cum


def point_at(points, cum, s):
    """State at L1 arc length s along a polyline."""
    s = max(0.0, min(float(s), cum[-1]))
    for i in range(len(points) - 1):
        if cum[i + 1] >= s - 1e-12:
            seg = cum[i + 1] - cum[i]
            t = 0.0 if seg <= 1e-12 else (s - cum[i]) / seg
            return lerp(points[i], points[i + 1], min(1.0, max(0.0, t)))
    return dict(points[-1])


def split_at_arc(points, s):
    """Return (prefix, suffix); prefix ends and suffix starts at the cut state."""
    cum = cumulative(points)
    cut = point_at(points, cum, s)
    prefix = [p for p, c in zip(points, cum) if c < s - 1e-9] + [cut]
    suffix = [cut] + [p for p, c in zip(points, cum) if c > s + 1e-9]
    return dedupe(prefix), dedupe(suffix)


def _segment_deviation(p, a, b):
    """Per-joint (max) distance from p to the closed segment a->b."""
    ab = [float(b[n]) - float(a[n]) for n in JOINTS]
    ap = [float(p[n]) - float(a[n]) for n in JOINTS]
    den = sum(x * x for x in ab)
    t = 0.0 if den <= 1e-18 else max(0.0, min(1.0, sum(x * y for x, y in zip(ap, ab)) / den))
    return max(abs(ap[c] - t * ab[c]) for c in range(len(JOINTS)))


def merge_collinear(points, tol=1e-7):
    """Drop vertices lying ON the straight segment that replaces them.

    Every dropped vertex since the last kept vertex is re-tested against the
    final chord, so a gently curving chain is never merged into a chord that
    leaves the checked geometry (the chord is a union of checked pieces)."""
    pts = dedupe(points)
    if len(pts) < 3:
        return pts
    out = [pts[0]]
    pending = []
    for i in range(1, len(pts) - 1):
        cand = pending + [pts[i]]
        if all(_segment_deviation(v, out[-1], pts[i + 1]) <= tol for v in cand):
            pending = cand
        else:
            out.append(pts[i])
            pending = []
    out.append(pts[-1])
    return out


def coarse_to_fine(n):
    """Indices 0..n ordered coarse-to-fine (endpoints first, then bisection).

    Collision regions usually span many fine samples, so a colliding segment is
    normally rejected after a handful of service calls."""
    order = [0, n] if n > 0 else [0]
    seen = set(order)
    step = 1 << max(0, (max(n, 1)).bit_length() - 1)
    while step >= 1:
        for k in range(step, n, step):
            if k not in seen:
                seen.add(k)
                order.append(k)
        step //= 2
    return order


# --------------------------------------------------------------------------
# Collision/clearance-checked straight segment test
# --------------------------------------------------------------------------
class SegmentChecker:
    """Callable ok(a, b): True iff every state on the straight joint-space
    segment, sampled with at most `fine_step` rad per joint, is valid and (if a
    clearance function is given) every state sampled every `clearance_step`
    rad has FK-origin proxy >= clearance_floor.

    `is_valid(q)` must be the real MoveIt state-validity check.  This class
    never weakens it; it only decides where to sample.
    """

    def __init__(self, is_valid, clearance=None, clearance_floor=0.0,
                 fine_step=0.004, clearance_step=0.04, call_budget=None):
        if not 0 < fine_step <= 0.008:
            raise ValueError('fine_step must be in (0, 0.008] rad')
        self.is_valid = is_valid
        self.clearance = clearance
        self.clearance_floor = float(clearance_floor)
        self.fine_step = float(fine_step)
        self.clearance_step = float(clearance_step)
        self.call_budget = call_budget
        self.valid_calls = 0
        self.clearance_calls = 0
        self.segments = 0
        self.rejected = 0
        self.accepted = []

    @property
    def calls(self):
        return self.valid_calls + self.clearance_calls

    def _spend(self):
        if self.call_budget is not None and self.calls >= self.call_budget:
            raise OptimizationBudgetExceeded('optimization service-call budget exhausted')

    def __call__(self, a, b, clearance=True):
        """clearance=False: collision validity only (used for pieces that
        keep the seed's own geometry, see reduce_vertices/verify_polyline)."""
        self.segments += 1
        d = linf(a, b)
        if d <= 1e-12:
            self._spend()
            self.valid_calls += 1
            ok = bool(self.is_valid(as_state(a)))
            self.rejected += (not ok)
            return ok
        n = max(1, int(math.ceil(d / self.fine_step)))
        for k in coarse_to_fine(n):
            self._spend()
            self.valid_calls += 1
            if not self.is_valid(lerp(a, b, k / n)):
                self.rejected += 1
                return False
        if clearance and self.clearance is not None:
            m = max(1, int(math.ceil(d / self.clearance_step)))
            for k in coarse_to_fine(m):
                self._spend()
                self.clearance_calls += 1
                if self.clearance(lerp(a, b, k / m)) < self.clearance_floor:
                    self.rejected += 1
                    return False
        self.accepted.append((as_state(a), as_state(b)))
        return True

    def covered(self, a, b, tol=1e-9):
        """True if a->b lies on a segment this checker has accepted."""
        for s, e in self.accepted:
            if _segment_deviation(a, s, e) <= tol and _segment_deviation(b, s, e) <= tol:
                return True
        return False


def _validity_only(ok, a, b):
    """Collision-only check if `ok` supports it (SegmentChecker), else ok(a, b)."""
    if isinstance(ok, SegmentChecker):
        return ok(a, b, clearance=False)
    return ok(a, b)


def verify_polyline(points, ok):
    """Final guarantee: every segment lies on a chord ok() accepted, or passes
    the fine collision check itself (retained seed geometry: the proxy floor
    is for NEW chords; the whole-path FK gates are applied by the runner).
    Raises InputPathInvalid naming the first failure."""
    covered = getattr(ok, 'covered', None)
    for i, (a, b) in enumerate(zip(points, points[1:])):
        if covered is not None and covered(a, b):
            continue
        if not _validity_only(ok, a, b):
            raise InputPathInvalid(f'segment {i} of the proposal failed the fine segment check '
                                   '(thin collision in the MoveIt seed between 0.008 rad samples)')


# --------------------------------------------------------------------------
# Time law (also used to compare proposals)
# --------------------------------------------------------------------------
def _segment_profile(d, vmax, amax):
    """Rest-to-rest profile with half-sine acceleration ramps (continuous
    acceleration, bounded jerk).  Returns (ramp_time, peak_speed, cruise_time)."""
    ramp_dist = math.pi * vmax * vmax / (4.0 * amax)
    if d >= 2.0 * ramp_dist:
        v = vmax
        cruise = (d - 2.0 * ramp_dist) / v
    else:
        v = math.sqrt(2.0 * amax * d / math.pi)
        cruise = 0.0
    ramp = math.pi * v / (2.0 * amax) if v > 0 else 0.0
    return ramp, v, cruise


def _profile_at(t, d, ramp, v, cruise, amax):
    """(s, sdot, sddot) at time t for the profile above."""
    if v <= 0:
        return 0.0, 0.0, 0.0
    a = (math.pi * v) / (2.0 * ramp)  # peak acceleration actually used
    total = 2.0 * ramp + cruise
    t = min(max(t, 0.0), total)
    if t <= ramp:
        w = math.pi * t / ramp
        s = (a * ramp / math.pi) * (t - (ramp / math.pi) * math.sin(w))
        sd = (a * ramp / math.pi) * (1.0 - math.cos(w))
        sdd = a * math.sin(w)
        return s, sd, sdd
    s_ramp = a * ramp * ramp / math.pi
    if t <= ramp + cruise:
        return s_ramp + v * (t - ramp), v, 0.0
    # Ramp down is the time-mirror of ramp up.
    s2, sd2, sdd2 = _profile_at(total - t, d, ramp, v, cruise, amax)
    return d - s2, sd2, -sdd2


def segment_duration(a, b, vmax=TIME_LAW_VMAX, amax=TIME_LAW_AMAX):
    d = linf(a, b)
    if d <= 1e-12:
        return 0.0
    ramp, _, cruise = _segment_profile(d, vmax, amax)
    return 2.0 * ramp + cruise


def estimate_duration(vertices, vmax=TIME_LAW_VMAX, amax=TIME_LAW_AMAX):
    return sum(segment_duration(a, b, vmax, amax) for a, b in zip(vertices, vertices[1:]))


def time_parameterize(vertices, vmax=TIME_LAW_VMAX, amax=TIME_LAW_AMAX, dt=TIME_LAW_DT):
    """Rest-to-rest time law along a joint-space polyline.

    The robot stops (zero velocity and acceleration) at every vertex, so the
    executed path is the checked polyline and not a corner-rounded variant of
    it.  Along each straight segment all joints move proportionally; the
    joint with the largest change moves at <= vmax with |acc| <= amax.
    Returns a list of (t, q, qd, qdd) with dict-valued q/qd/qdd.
    """
    if not (0 < vmax and 0 < amax and 0 < dt):
        raise ValueError('time law limits must be positive')
    pts = dedupe(vertices)
    if len(pts) < 2:
        raise ValueError('need at least two distinct vertices')
    zero = {n: 0.0 for n in JOINTS}
    samples = [(0.0, dict(pts[0]), dict(zero), dict(zero))]
    t0 = 0.0
    for a, b in zip(pts, pts[1:]):
        d = linf(a, b)
        ramp, v, cruise = _segment_profile(d, vmax, amax)
        total = 2.0 * ramp + cruise
        u = {n: (float(b[n]) - float(a[n])) / d for n in JOINTS}
        k = 1
        while k * dt < total - 1e-3:
            s, sd, sdd = _profile_at(k * dt, d, ramp, v, cruise, amax)
            samples.append((t0 + k * dt,
                            {n: float(a[n]) + u[n] * s for n in JOINTS},
                            {n: u[n] * sd for n in JOINTS},
                            {n: u[n] * sdd for n in JOINTS}))
            k += 1
        samples.append((t0 + total, dict(b), dict(zero), dict(zero)))
        t0 += total
    return samples


# --------------------------------------------------------------------------
# Geometric proposals (all changes go through ok(a, b))
# --------------------------------------------------------------------------
def _cost(points, vmax=TIME_LAW_VMAX, amax=TIME_LAW_AMAX):
    return length(points), estimate_duration(points, vmax, amax)


def _better(new, old, len_tol=1e-4, time_tol=0.2):
    """Strictly shorter in L1, or equal L1 (within tol) and clearly faster."""
    return (new[0] < old[0] - len_tol or
            (new[0] <= old[0] + 1e-9 and new[1] < old[1] - time_tol))


def _chord_deviation(points, i, j):
    """Largest per-joint deviation of points[i+1:j] from chord points[i]->points[j]."""
    a, b = points[i], points[j]
    ab = [float(b[n]) - float(a[n]) for n in JOINTS]
    denom = sum(x * x for x in ab)
    best_k, best_d = i + 1, -1.0
    for k in range(i + 1, j):
        p = points[k]
        ap = [float(p[n]) - float(a[n]) for n in JOINTS]
        t = 0.0 if denom <= 1e-18 else max(0.0, min(1.0, sum(x * y for x, y in zip(ap, ab)) / denom))
        dev = max(abs(ap[c] - t * ab[c]) for c in range(len(JOINTS)))
        if dev > best_d:
            best_k, best_d = k, dev
    return best_k, best_d


def reduce_vertices(points, ok, tol=VERTEX_REDUCTION_TOL_RAD):
    """Douglas-Peucker style reduction of an ALREADY VALIDATED dense polyline.

    A chord replaces a run of waypoints only if the run deviates from it by
    <= tol rad on every joint AND the chord passes the fine collision check
    (no proxy floor: the chord stays within tol of the seed).  Consecutive input
    waypoints are kept as they are; optimize_polyline() verifies every
    retained piece at the end (verify_polyline).
    """
    pts = dedupe(points)
    if len(pts) <= 2:
        return pts
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        k, dev = _chord_deviation(pts, i, j)
        if dev <= tol and _validity_only(ok, pts[i], pts[j]):
            continue
        if dev <= tol:
            k = (i + j) // 2  # nearly straight but chord rejected: bisect
        keep[k] = True
        stack.append((k, j))
        stack.append((i, k))
    return [p for p, kp in zip(pts, keep) if kp]


def greedy_shortcut(points, ok, probes=16):
    """From each vertex jump to the farthest probed vertex with a valid chord.

    If no probe is visible the next input vertex is used (an input segment,
    verified at the end by optimize_polyline).  Always terminates."""
    pts = dedupe(points)
    if len(pts) <= 2:
        return pts
    cum = cumulative(pts)
    out = [pts[0]]
    i, last = 0, len(pts) - 1
    while i < last:
        span = cum[last] - cum[i]
        cands = [last]
        for f in [k / probes for k in range(probes - 1, 0, -1)]:
            target = cum[i] + f * span
            j = min(range(i + 1, last + 1), key=lambda idx: abs(cum[idx] - target))
            if j not in cands:
                cands.append(j)
        cands = sorted({j for j in cands if j > i + 1}, reverse=True)
        nxt = None
        for j in cands:
            if ok(pts[i], pts[j]):
                nxt = j
                break
        if nxt is None:
            nxt = i + 1
        out.append(pts[nxt])
        i = nxt
    return out


def arc_shortcuts(points, ok, arcs=SIM_SHORTCUT_ARCS, min_arc=0.0, rounds=2):
    """Simulation-style chords between interior arc fractions.

    Fractions refer to the current path; a chord may not start before the
    absolute arc `min_arc` (protected prefix)."""
    pts = dedupe(points)
    for _ in range(rounds):
        improved = False
        for fa, fb in arcs:
            cum = cumulative(pts)
            total = cum[-1]
            sa, sb = fa * total, fb * total
            if sa < min_arc - 1e-9 or sb - sa < 0.05 * total:
                continue
            qa, qb = point_at(pts, cum, sa), point_at(pts, cum, sb)
            proposal = dedupe([p for p, c in zip(pts, cum) if c < sa - 1e-9] + [qa, qb] +
                              [p for p, c in zip(pts, cum) if c > sb + 1e-9])
            if not _better(_cost(proposal), _cost(pts)):
                continue
            if ok(qa, qb):
                pts = proposal
                improved = True
        if not improved:
            break
    return pts


def corner_cut(points, ok, min_arc=0.0, fractions=(0.5, 0.25), rounds=2, max_vertices=12):
    """Replace a corner v (between p and n) with a chord lerp(v,p,t)->lerp(v,n,t)."""
    pts = dedupe(points)
    for _ in range(rounds):
        improved = False
        m = 1
        while m < len(pts) - 1:
            if len(pts) >= max_vertices:
                return pts
            cum = cumulative(pts)
            if cum[m] < min_arc + 1e-9:
                m += 1
                continue
            p, v, n = pts[m - 1], pts[m], pts[m + 1]
            done = False
            for t in fractions:
                qa, qb = lerp(v, p, t), lerp(v, n, t)
                proposal = pts[:m] + [qa, qb] + pts[m + 1:]
                if cumulative(pts[:m] + [qa])[-1] < min_arc - 1e-9:
                    continue  # would cut into the protected prefix
                if not _better(_cost(proposal), _cost(pts)):
                    continue
                if ok(qa, qb):
                    pts = dedupe(proposal)
                    improved = done = True
                    break
            m += 2 if done else 1
        if not improved:
            break
    return pts


def optimize_polyline(points, ok, protect_fraction=0.20, vertex_tol=VERTEX_REDUCTION_TOL_RAD,
                      max_vertices=12):
    """Full proposal pipeline for one validated RRTConnect path.

    1. collision-checked vertex reduction (<= vertex_tol deviation)
    2. keep the first `protect_fraction` of the route (initial escape)
    3. greedy farthest-visible shortcutting on the remainder
    4. the simulation's eight arc shortcuts
    5. bounded corner cutting (fewer stops / shorter time)
    Every output segment is verified at the end: it is part of a chord that
    ok() accepted, or it is checked by ok() itself.  Raises
    OptimizationBudgetExceeded if the checker's budget is used up and
    InputPathInvalid if a retained input piece fails ok().
    """
    if not 0.0 <= protect_fraction < 0.9:
        raise ValueError('protect_fraction must be in [0, 0.9)')
    pts = reduce_vertices(points, ok, vertex_tol)
    total = length(pts)
    protect_arc = protect_fraction * total
    if protect_arc > 1e-9:
        prefix, suffix = split_at_arc(pts, protect_arc)
    else:
        prefix, suffix = [pts[0]], pts
    suffix = greedy_shortcut(suffix, ok)
    pts = dedupe(prefix + suffix[1:])
    pts = arc_shortcuts(pts, ok, min_arc=protect_arc)
    pts = corner_cut(pts, ok, min_arc=protect_arc, max_vertices=max_vertices)
    pts = merge_collinear(pts)
    verify_polyline(pts, ok)
    return pts


# --------------------------------------------------------------------------
# Gates and ranking (pure; thresholds supplied by the runner)
# --------------------------------------------------------------------------
def proxy_metrics(proximity):
    """Metrics from 41 FK-origin proxy samples (same slicing as runner v2)."""
    if len(proximity) < 11:
        raise ValueError('need >= 11 proxy samples')
    early = proximity[:9]
    initial, early_min, minimum = proximity[0], min(early), min(proximity)
    return dict(initial=initial, early_min=early_min, minimum=minimum,
                early_gain=early[-1] - initial, early_dip=max(0.0, initial - early_min))


def proxy_gate_reasons(m, *, min_start, min_early, min_path, min_gain, max_dip):
    reasons = []
    if m['initial'] < min_start:
        reasons.append('fk_start')
    if m['early_min'] < min_early:
        reasons.append('fk_early_min')
    if m['minimum'] < min_path:
        reasons.append('fk_path_min')
    if m['early_gain'] < min_gain:
        reasons.append('fk_early_gain')
    if m['early_dip'] > max_dip:
        reasons.append('fk_early_dip')
    return reasons


def length_gate_reasons(path_length, direct, seconds, *, max_abs, max_ratio, max_duration):
    reasons = []
    if path_length > max_abs:
        reasons.append('length_abs')
    if path_length > max_ratio * direct:
        reasons.append('length_ratio')
    if seconds > max_duration:
        reasons.append('duration')
    return reasons


def optimized_proxy_floor(baseline_min, hard_min, cap=OPT_PROXY_FLOOR_CAP_M):
    """FK-origin proxy floor for shortened paths (simulation policy, capped)."""
    relative = SIM_MIN_BASELINE_RETAIN_FRACTION * float(baseline_min)
    if cap is not None:
        relative = min(cap, relative)
    return max(float(hard_min), min(SIM_MIN_OPTIMIZED_PROXY_M, float(baseline_min)), relative)


def rank_cost(path_length, best_length, minimum, turning, preferred, hard_min):
    """Unchanged v2 ranking: 0.65 length/best + 0.27 proxy deficit + 0.08 turning."""
    deficit = min(1., max(0., (preferred - minimum) / (preferred - hard_min)))
    return .65 * (path_length / best_length) + .27 * deficit + .08 * turning


def joint_turning(states, sample_at_fraction):
    """Same normalized turning heuristic as runner v2 / simulation clearance.py."""
    pts = [sample_at_fraction(states, i / 50.) for i in range(51)]
    vecs = []
    for a, b in zip(pts, pts[1:]):
        v = [float(b[n]) - float(a[n]) for n in JOINTS]
        norm = math.sqrt(sum(t * t for t in v))
        if norm > 1.e-7:
            vecs.append([t / norm for t in v])
    total = 0.
    for a, b in zip(vecs, vecs[1:]):
        dot = max(-1., min(1., sum(x * y for x, y in zip(a, b))))
        total += math.acos(dot)
    return min(1., total / (6. * math.pi))


def excursion_breakdown(states, start, goal):
    """Per-joint travel beyond the monotonic start->goal change (diagnostic).

    L1 length - L1 direct == sum of these values; it shows WHICH joints make a
    candidate long (e.g. a wrist swinging out and back)."""
    out = {}
    for n in JOINTS:
        travel = sum(abs(float(b[n]) - float(a[n])) for a, b in zip(states, states[1:]))
        out[n] = travel - abs(float(goal[n]) - float(start[n]))
    return out
