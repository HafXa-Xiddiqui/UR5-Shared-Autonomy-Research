#!/usr/bin/env python3
"""ROS-free helpers for the UR5 + UR7e coordination experiments (SIMULATION ONLY).

Everything here is pure Python so it can be unit tested without ROS, MoveIt or
Gazebo (see ../tests/test_coordination_utils.py).  Nothing in this module
accepts a trajectory for execution: MoveIt state-validity checks in the
calling scripts remain the only acceptance criterion.
"""
import math
import xml.etree.ElementTree as ET

TWO_PI = 2.0 * math.pi

# Shared-workspace vias with >= 4 cm reach margin for BOTH arms at the fixed
# downward palm orientation (offline analysis of dual_robot.urdf, see
# docs/MULTI_ROBOT_RELIABILITY_AND_SPEED.md).  They are tried AFTER the
# original six candidates have been screened, never instead of them.
BALANCED_VIA_CANDIDATES = (
    (-0.04, 0.00, 1.00),
    (-0.02, 0.04, 1.03),
    (0.00, -0.05, 1.00),
    (0.00, 0.00, 1.02),
)

# |elbow| below this is close to the stretched-arm singularity; IK there is
# erratic and RRTConnect has little room.  Used only to rank candidates.
STRETCH_ELBOW_RAD = 0.30

# ---------------------------------------------------------------------------
# MoveIt error codes -> failure classes (moveit_msgs/MoveItErrorCodes)
# ---------------------------------------------------------------------------
MOVEIT_CODE_NAMES = {
    1: 'SUCCESS', 99999: 'FAILURE', -1: 'PLANNING_FAILED', -2: 'INVALID_MOTION_PLAN',
    -3: 'MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE', -4: 'CONTROL_FAILED',
    -5: 'UNABLE_TO_AQUIRE_SENSOR_DATA', -6: 'TIMED_OUT', -7: 'PREEMPTED',
    -10: 'START_STATE_IN_COLLISION', -11: 'START_STATE_VIOLATES_PATH_CONSTRAINTS',
    -12: 'GOAL_IN_COLLISION', -13: 'GOAL_VIOLATES_PATH_CONSTRAINTS',
    -14: 'GOAL_CONSTRAINTS_VIOLATED', -15: 'INVALID_GROUP_NAME',
    -16: 'INVALID_GOAL_CONSTRAINTS', -17: 'INVALID_ROBOT_STATE', -21: 'FRAME_TRANSFORM_FAILURE',
    -22: 'COLLISION_CHECKING_UNAVAILABLE', -23: 'ROBOT_STATE_STALE', -25: 'COMMUNICATION_FAILURE',
    -26: 'START_STATE_INVALID', -27: 'GOAL_STATE_INVALID', -29: 'CRASH', -30: 'ABORT',
    -31: 'NO_IK_SOLUTION',
}

# Failure classes used in all diagnostics (one per distinct cause)
NO_IK = 'no_ik_solution'                 # pose not reachable (KDL found nothing)
IK_IN_COLLISION = 'ik_only_in_collision' # reachable, but every solution collides
START_INVALID = 'invalid_start_state'
GOAL_INVALID = 'invalid_goal_state'
PLANNER_TIMEOUT = 'planner_timeout'
PLANNER_SEARCH = 'rrtconnect_search_failure'   # OMPL found no path / generic FAILURE
VALIDATION = 'trajectory_validation_failure'   # local dense check rejected the path
NO_CONFLICT = 'no_nominal_conflict'            # valid pair, but it is safe
SERVICE = 'service_failure'

RETRYABLE = {PLANNER_TIMEOUT, PLANNER_SEARCH, VALIDATION}


def classify_moveit_code(code):
    """Map a MoveIt error code to a failure class (None for SUCCESS)."""
    code = int(code)
    if code == 1:
        return None
    if code in (-10, -11, -26, -17):
        return START_INVALID
    if code in (-12, -13, -14, -16, -27):
        return GOAL_INVALID
    if code == -6:
        return PLANNER_TIMEOUT
    if code == -31:
        return NO_IK
    if code in (-2, -3):
        return VALIDATION
    if code in (-22, -25, -29, -30):
        return SERVICE
    # -1 PLANNING_FAILED and 99999 FAILURE: MoveIt reports both "Unable to
    # solve the planning problem" (search exhausted its time) and a
    # ValidateSolution rejection this way; move_group's log tells which.
    return PLANNER_SEARCH


# ---------------------------------------------------------------------------
# SIMULATION ONLY: C1 continuous, shape-preserving trajectory resampling.
# ---------------------------------------------------------------------------
def smooth_joint_plan(plan, step_s=0.05, tangent_scale=0.75, max_points=4000):
    """Return a NEW trajectory sampled from piecewise cubic Hermite curves.

    Per-joint PCHIP-style slopes are zero at reversals and holds; other slopes
    are bounded by adjacent secants so that the cubic stays inside each pair
    of joint waypoint endpoints. This does NOT establish collision safety:
    the calling ROS code MUST recheck every modified trajectory against the
    *live* planning scene, and the full simultaneous robot pair before motion.

    Dense output points are position-only because the installed controller's
    interpolation mode is not assumed. At <=50 ms, linear controller segments
    approximate the C1 smooth curve without large velocity jumps.
    """
    if not 0.015 <= step_s <= 0.25:
        raise ValueError('step_s must be between 0.015 and 0.25')
    if not 0.0 <= tangent_scale <= 1.0:
        raise ValueError('tangent_scale must be between 0 and 1')
    points = plan['points']
    if len(points) < 3:
        return dict(plan, points=[{'time':float(p['time']),
                                   'positions':list(p['positions'])} for p in points])
    times = [float(p['time']) for p in points]
    q = [list(map(float,p['positions'])) for p in points]
    n = len(q[0])
    if any(len(row)!=n or not all(math.isfinite(x) for x in row) for row in q):
        raise ValueError('invalid positions')
    h = [b-a for a,b in zip(times,times[1:])]
    if any(not math.isfinite(dt) or dt <= 0 for dt in h):
        raise ValueError('nonmonotonic knot times')
    slopes = [[(q[i+1][j]-q[i][j])/h[i] for j in range(n)] for i in range(len(h))]
    derivatives = [[0.0]*n for _ in q]
    # Keep start and end at rest. Holds/reversals also enforce zero velocity.
    for i in range(1,len(q)-1):
        for j in range(n):
            before,after = slopes[i-1][j],slopes[i][j]
            if before*after <= 0 or abs(before)<1e-12 or abs(after)<1e-12:
                continue
            # Weighted harmonic mean is shape-preserving and handles uneven dt.
            w1=2*h[i]+h[i-1]
            w2=h[i]+2*h[i-1]
            deriv=(w1+w2)/(w1/before+w2/after)
            derivatives[i][j]=tangent_scale*deriv
    out=[{'time':times[0],'positions':list(q[0])}]
    for i,dt in enumerate(h):
        count=max(1,math.ceil(dt/step_s))
        if len(out)+count > max_points:
            raise ValueError('trajectory too long to smooth at this resolution')
        for k in range(1,count+1):
            u=k/count
            u2=u*u;u3=u2*u
            a=2*u3-3*u2+1
            b=u3-2*u2+u
            c=-2*u3+3*u2
            d=u3-u2
            vals=[a*q[i][j]+b*dt*derivatives[i][j]+c*q[i+1][j]+d*dt*derivatives[i+1][j]
                  for j in range(n)]
            # Guard against numerical overshoot; any unexpected overshoot is a
            # hard failure instead of silently changing the collision path.
            for j,val in enumerate(vals):
                lo=min(q[i][j],q[i+1][j])-1e-8
                hi=max(q[i][j],q[i+1][j])+1e-8
                if not lo <= val <= hi:
                    raise ValueError('spline overshot waypoint bounds')
            out.append({'time':times[i]+u*dt,
                        'positions':vals})
    out[-1]['time']=times[-1]
    out[-1]['positions']=list(q[-1])
    result=dict(plan)
    result['points']=out
    # The old path's collision validation applies only to its OLD geometry.
    result.pop('validated',None)
    result['smoothing']={'method':'shape_preserving_cubic_dense_position_sampling',
                         'original_waypoints':len(points),
                         'new_waypoints':len(out),
                         'sample_step_s':step_s}
    return result


# ---------------------------------------------------------------------------
# Joint limits, angle equivalents, IK branch selection
# ---------------------------------------------------------------------------
def load_joint_limits(urdf_path, joint_names):
    """{joint: (lower, upper)} for revolute joints from a URDF file."""
    root = ET.parse(urdf_path).getroot()
    out = {}
    for j in root.findall('joint'):
        name = j.get('name')
        if name not in joint_names:
            continue
        lim = j.find('limit')
        if j.get('type') == 'continuous' or lim is None:
            out[name] = (-math.inf, math.inf)
        else:
            out[name] = (float(lim.get('lower')), float(lim.get('upper')))
    missing = set(joint_names) - set(out)
    if missing:
        raise RuntimeError(f'Joint limits missing in URDF: {sorted(missing)}')
    return out


def nearest_equivalent(value, reference, lower, upper):
    """value + 2*pi*k closest to reference within [lower, upper].

    For a revolute joint, q and q + 2*pi*k give the SAME link pose, so this
    changes the path to the goal (shorter), never the goal pose itself.
    """
    if not math.isfinite(value):
        raise ValueError('non-finite joint value')
    k = round((reference - value) / TWO_PI)
    best = None
    for kk in (k - 1, k, k + 1):
        cand = value + kk * TWO_PI
        if lower - 1e-9 <= cand <= upper + 1e-9:
            if best is None or abs(cand - reference) < abs(best - reference):
                best = cand
    return value if best is None else best


def normalize_solution(solution, reference, limits):
    """Apply nearest_equivalent to every joint of an IK solution."""
    return {n: nearest_equivalent(float(v), float(reference[n]), *limits[n])
            for n, v in solution.items()}


def joint_l2(a, b, names):
    return math.sqrt(sum((float(a[n]) - float(b[n])) ** 2 for n in names))


def joint_linf(a, b, names):
    return max(abs(float(a[n]) - float(b[n])) for n in names)


def rank_ik_solutions(solutions, start, names, duplicate_tol=0.05):
    """Distinct solutions sorted by joint-space L2 distance from start."""
    ranked = sorted(solutions, key=lambda s: joint_l2(s, start, names))
    out = []
    for s in ranked:
        if all(joint_l2(s, o, names) > duplicate_tol for o in out):
            out.append(s)
    return out


def seed_states(start, names, home, limits, count, rng, sigma=0.35):
    """Deterministic list of IK seeds: start, home, then jitters around start."""
    seeds = [dict(start)]
    if count > 1:
        seeds.append({n: float(h) for n, h in zip(names, home)})
    while len(seeds) < count:
        s = {}
        for n in names:
            lo, hi = limits[n]
            s[n] = min(hi, max(lo, float(start[n]) + rng.gauss(0.0, sigma)))
        seeds.append(s)
    return seeds[:max(1, count)]


def retry_schedule(retries, n_solutions, budgets=(5.0, 10.0, 15.0)):
    """[(solution_index, planning_time_s)] for bounded planning retries.

    Same goal first with a growing budget; the second-closest IK branch is
    tried once if available (a goal in a narrow region is a common cause of
    repeated RRTConnect failure)."""
    sched = []
    for k in range(max(1, retries)):
        budget = budgets[min(k, len(budgets) - 1)]
        idx = 1 if (k == 2 and n_solutions > 1) else 0
        sched.append((idx, budget))
    return sched


# ---------------------------------------------------------------------------
# Trajectory sampling and metrics
# ---------------------------------------------------------------------------
def max_joint_speed(plan, scale=1.0):
    """Largest finite-difference joint speed (rad/s of execution time)."""
    best = 0.0
    pts = plan['points']
    for a, b in zip(pts, pts[1:]):
        dt = (b['time'] - a['time']) * scale
        if dt <= 0:
            continue
        dq = max(abs(x - y) for x, y in zip(a['positions'], b['positions']))
        best = max(best, dq / dt)
    return best


def combined_sample_count(plans, delays, scale, dt, max_dq, skew):
    """Number of time samples so that NO joint of either robot moves more than
    max_dq between consecutive samples (and never fewer than the time step dt
    asks for).  Keeps the combined check equally fine when motions get faster."""
    tmax = max(delays[r] + plans[r]['points'][-1]['time'] * scale for r in plans)
    max_t = tmax + abs(skew) + .12
    speed = max(max_joint_speed(p, scale) for p in plans.values())
    dt_eff = dt if speed <= 0 else min(dt, max_dq / speed)
    return max_t, max(1, math.ceil(max_t / dt_eff))


def trajectory_metrics(plan, scale=1.0, stop_tol=1e-4):
    """Duration, L2 / L1 joint path length, stops and finite-difference smoothness.

    UR joints here are bounded revolute joints (no angle wrapping applies to
    the path length: q and q+2pi are physically different trajectories)."""
    pts = plan['points']
    l2 = l1 = 0.0
    moving_time = hold_time = 0.0
    vel = []
    for a, b in zip(pts, pts[1:]):
        dq = [y - x for x, y in zip(a['positions'], b['positions'])]
        dt = (b['time'] - a['time']) * scale
        l2 += math.sqrt(sum(x * x for x in dq))
        l1 += sum(abs(x) for x in dq)
        if max(map(abs, dq)) < 1e-9:
            hold_time += dt
        else:
            moving_time += dt
        vel.append([x / dt if dt > 0 else 0.0 for x in dq])
    speeds = [max(map(abs, v)) if v else 0.0 for v in vel]
    # interior stops: speed drops to ~0 between moving segments
    stops = sum(1 for i in range(1, len(speeds) - 1)
                if speeds[i] < stop_tol and speeds[i - 1] >= stop_tol and speeds[i + 1] >= stop_tol)
    acc = []
    for i in range(1, len(vel)):
        dt = 0.5 * ((pts[i + 1]['time'] - pts[i - 1]['time']) * scale)
        if dt > 0:
            acc.append(max(abs(x - y) / dt for x, y in zip(vel[i], vel[i - 1])))
    start, goal = pts[0]['positions'], pts[-1]['positions']
    direct = math.sqrt(sum((x - y) ** 2 for x, y in zip(start, goal)))
    return {
        'duration_s': (pts[-1]['time'] - pts[0]['time']) * scale,
        'moving_s': moving_time, 'hold_s': hold_time,
        'path_length_l2_rad': l2, 'path_length_l1_rad': l1, 'direct_l2_rad': direct,
        'waypoints': len(pts), 'interior_stops': stops,
        'max_speed_rad_s': max(speeds) if speeds else 0.0,
        'max_fd_accel_rad_s2': max(acc) if acc else 0.0,
    }


# ---------------------------------------------------------------------------
# Coordination: smallest validated hold
# ---------------------------------------------------------------------------
def find_min_hold(is_safe, lo, hi, tol=0.5, max_checks=12):
    """Smallest hold h in [lo, hi] with is_safe(h) True, assuming (and only
    using as a search heuristic) that safety is monotone in h.

    is_safe() must perform the real combined collision check; the caller
    re-validates the returned hold at full resolution anyway.  Returns
    (hold or None, list of (hold, safe) evaluations)."""
    log = []

    def check(h):
        ok = bool(is_safe(h))
        log.append((round(h, 3), ok))
        return ok

    if check(lo):
        return lo, log
    # exponential search for a safe upper bound
    h_safe, h_unsafe, step = None, lo, max(tol, 1.0)
    h = lo + step
    while h <= hi and len(log) < max_checks:
        if check(h):
            h_safe = h
            break
        h_unsafe = h
        step *= 2.0
        h = min(hi, lo + step) if h < hi else hi + 1
    if h_safe is None:
        if len(log) < max_checks and h_unsafe < hi and check(hi):
            h_safe = hi
        else:
            return None, log
    # bisection between last unsafe and first safe
    while h_safe - h_unsafe > tol and len(log) < max_checks:
        mid = 0.5 * (h_safe + h_unsafe)
        if check(mid):
            h_safe = mid
        else:
            h_unsafe = mid
    return h_safe, log


def schedule_breakdown(trajectories, delays, scale):
    """Per-robot wall-time decomposition of a coordinated execution."""
    out = {}
    end = 0.0
    for r, p in trajectories.items():
        m = trajectory_metrics(p, scale)
        finish = delays[r] + m['duration_s']
        end = max(end, finish)
        out[r] = {'start_delay_s': delays[r], 'moving_s': m['moving_s'],
                  'hold_s': m['hold_s'], 'finish_s': finish,
                  'path_length_l2_rad': m['path_length_l2_rad']}
    for r in out:
        out[r]['idle_after_finish_s'] = end - out[r]['finish_s']
    out['total_s'] = end
    return out


# ---------------------------------------------------------------------------
# Gazebo request text
# ---------------------------------------------------------------------------
def gz_pose_text(name, xyz, quat):
    x, y, z = xyz
    qx, qy, qz, qw = quat
    return (f'name: "{name}", position: {{x: {x:.7f}, y: {y:.7f}, z: {z:.7f}}}, '
            f'orientation: {{x: {qx:.7f}, y: {qy:.7f}, z: {qz:.7f}, w: {qw:.7f}}}')


def gz_pose_vector_text(entries):
    """protobuf text for gz.msgs.Pose_V from [(name, xyz, quat), ...]."""
    return ' '.join('pose: {' + gz_pose_text(*e) + '}' for e in entries)
