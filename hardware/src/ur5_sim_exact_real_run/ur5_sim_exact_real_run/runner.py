"""Experimental *real-hardware* replay of the v1.8.1 mock geometry scenario.

NOT safety-rated, NOT physical-obstacle detection, and NOT a drop-in copy of
mock Servo control. External operator review is mandatory before both stages
of actual physical movement. Software cancel is not an emergency stop.

v0.2 (post-stop replanning): every MoveIt-successful RRTConnect candidate is
used as a collision-free SEED for collision-checked geometric shortening
(replan_optimization.py).  The shortened path receives its own conservative
rest-to-rest time law and must pass exactly the same acceptance chain as an
unmodified candidate: timing checker, dense MoveIt state validity, upper TCP
workspace, length/ratio/duration gates and FK-origin early-escape gates.
Every rejection is counted by category so planning failures, length,
duration, clearance-heuristic and validation failures are never conflated.
"""
import argparse
import json
import math
import os
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.srv import GetMotionPlan, GetPositionFK
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ur5_real_return_start.main import (
    retime_small_return_trajectory, check_return_trajectory_timing, MAX_RETURN_DURATION,
)
from .scenario import (RealReactive, mock_goal_candidates, _states_from_trajectory,
                       _goal_constraints, VIRTUAL_BOX)
from .logic import JOINTS, maxdiff, path_fraction, sample_at_fraction, length
from . import replan_optimization as ropt

START_TOL = 0.020
LIVE_DRIFT = 0.010
STOP_TRIGGER = 0.22
STOP_PROGRESS_MAX = 0.45


# Real hardware: explicit *candidate acceptance* limits, not safety-rated values.
# 6.5 joint-rad and the 5 cm FK-origin proxy are borrowed from the mock's
# algorithm; FK origin distances ARE NOT clearances to physical robot geometry.
# NOTE: the mock measured 6.5 rad with an L2 joint metric; here it is applied
# to the L1 metric (logic.length), which is stricter.  Unchanged in v0.2.
MAX_REPLAN_JOINT_LENGTH = 6.5
MAX_REPLAN_TO_DIRECT_RATIO = 3.0   # reject conspicuously long joint-space detours
# 180 s is never reached in practice: check_return_trajectory_timing() (used by
# every candidate) already rejects anything over MAX_RETURN_DURATION (120 s).
# Such rejections are reported as 'timing'.  Unchanged in v0.2.
MAX_REPLAN_DURATION_S = 180.0
MOCK_MIN_PATH_FK_PROXY_M = 0.050
MOCK_MIN_EARLY_FK_PROXY_M = 0.025
MOCK_MIN_START_FK_PROXY_M = 0.035
MOCK_MIN_EARLY_GAIN_M = 0.005
MOCK_MAX_EARLY_DIP_M = 0.0075
MOCK_SOFT_PREFERRED_PROXY_M = 0.12
PROXY_LINKS = ('wrist_3_link', 'wrist_2_link', 'forearm_link')

# Post-stop search.  Same request as scenario.plan(); same stop rule as v2.
# In the stock Jazzy ur_moveit_config, 'RRTConnectkConfigDefault' is not a
# defined planner config: move_group warns and uses the group default, which
# is geometric::RRTConnect.  Kept identical to scenario.plan() on purpose.
REPLAN_PLANNER_ID = 'RRTConnectkConfigDefault'
REPLAN_TIME_BUDGET_S = 14.0
MAX_REPLAN_ATTEMPTS = 30
MIN_REPLAN_ATTEMPTS = 6
REQUIRED_ELIGIBLE = 2
REPLAN_SEARCH_BUDGET_S = 900.0     # stop starting new attempts after this
OPT_CALL_BUDGET = 6000             # MoveIt service calls per shortening proposal

REPLAN_RECORD_DIR = Path.home() / 'ur5_reactive_ws' / 'replan_records'

MOVEIT_CODES = {
    1: 'SUCCESS', 99999: 'FAILURE', -1: 'PLANNING_FAILED', -2: 'INVALID_MOTION_PLAN',
    -3: 'MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE', -4: 'CONTROL_FAILED',
    -6: 'TIMED_OUT', -7: 'PREEMPTED', -10: 'START_STATE_IN_COLLISION',
    -12: 'GOAL_IN_COLLISION', -14: 'GOAL_CONSTRAINTS_VIOLATED', -26: 'START_STATE_INVALID',
    -27: 'GOAL_STATE_INVALID', -31: 'NO_IK_SOLUTION',
}


class CandidateRejected(RuntimeError):
    """A single candidate failed one acceptance step (never a hard abort)."""

    def __init__(self, category, message, **info):
        super().__init__(f'[{category}] {message}')
        self.category = category
        self.info = info


def _box_origin_proxy(point, center, side):
    # Axis-aligned bounding box in base_link; point-to-box distance, NOT body clearance.
    half = float(side) / 2.0
    return math.sqrt(sum(max(abs(float(a) - float(b)) - half, 0.) ** 2
                         for a, b in zip(point, center)))


def _joint_turning(states):
    # Same normalized joint-turning heuristic as simulation/clearance.py.
    return ropt.joint_turning(states, sample_at_fraction)


def _trajectory_seconds(traj):
    t = traj.points[-1].time_from_start
    return float(t.sec) + float(t.nanosec) * 1.e-9


def _rank(c, best_length):
    # Mirror simulation's scoring weights ONLY for eligible candidates:
    # length 65%, soft FK-origin proxy deficit 27%, joint turning 8%.
    return ropt.rank_cost(c['length'], best_length, c['minimum'], c['turning'],
                          MOCK_SOFT_PREFERRED_PROXY_M, MOCK_MIN_PATH_FK_PROXY_M)


def _confirmation(label, phrase):
    print('\n'+label, flush=True)
    print('  Confirm correct UR5 calibration, current tool, fixtures and collision geometry.', flush=True)
    print('  Review the COMPLETE displayed trajectory in RViz and physically swept space.', flush=True)
    print('  No people or objects in the entire possible robot swept workspace.', flush=True)
    print('  Pendant speed 5-10%, emergency stop available, operator continuously present.', flush=True)
    print('  Software cancel is NOT safety-rated, and no physical object is detected.', flush=True)
    if input('Approve THIS reviewed movement? Type y (anything else aborts): ').strip().lower() != 'y':
        raise RuntimeError('Operator did not authorize real motion; nothing sent')


def _utc_stamp():
    return datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')


def _jsonable_states(states):
    return [[float(q[n]) for n in JOINTS] for q in states]


class OriginalSimRealRunner(RealReactive):
    def __init__(self):
        super().__init__()
        self.get_logger().warn('EXPERIMENTAL REAL UR5 EXECUTION ENABLED: original simulated start/goal/virtual obstacle. NOT SAFETY-RATED.')
        self.extended_preview=True
        self.optimize_replans=True

    def _prepare(self, route, start, goal, label):
        traj=route.joint_trajectory
        original, retimed, factor=retime_small_return_trajectory(traj)
        check_return_trajectory_timing(traj)
        states=self.validate_path(traj,start,goal)
        self.check_upper_path(states,label)
        self.get_logger().info(f'{label}: {len(states)} sampled states; conservative time {original:.1f}s -> {retimed:.1f}s')
        return traj, states

    def _recheck(self, traj, start, goal, *, return_route=False):
        self.require_real_robot()
        self.require_operational(stable=True)
        if maxdiff(self.actual_joints(), start) > LIVE_DRIFT:
            raise RuntimeError('Live joints changed since trajectory review; refusing motion')
        # Apply the same route-specific path envelope at execution recheck.
        # Only the return-to-simulation-start may use the already reviewed
        # 12 joint-rad envelope; later stages remain restricted to 6.5.
        previous = getattr(self, 'return_route_preview', False)
        try:
            self.return_route_preview = bool(return_route)
            self.validate_path(traj,start,goal)
        finally:
            self.return_route_preview = previous
        check_return_trajectory_timing(traj)

    def _future(self, future, timeout, label):
        deadline=time.monotonic()+timeout
        while rclpy.ok() and not future.done() and time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.05)
        if not future.done():
            raise RuntimeError(f'{label} timed out. Do not assume the robot has stopped.')
        if future.exception():
            raise RuntimeError(f'{label}: {future.exception()}')
        return future.result()

    def _send(self, traj):
        if not self.action.wait_for_server(timeout_sec=6.0):
            raise RuntimeError('Scaled trajectory action server not available')
        goal=FollowJointTrajectory.Goal()
        goal.trajectory=traj
        handle=self._future(self.action.send_goal_async(goal),12.,'UR action submission')
        if handle is None or not handle.accepted:
            raise RuntimeError('UR5 action server rejected trajectory')
        self.goal_handle=handle
        return handle.get_result_async()

    def _wait_stable(self, seconds=1.5):
        self.require_operational(stable=True)
        beginning=self.actual_joints()
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            self.spin(.10)
            self.require_operational(stable=True)
            if maxdiff(beginning, self.actual_joints())>.008:
                raise RuntimeError('UR5 did not remain stationary during observation')
        return self.actual_joints()

    def _move_to(self, traj, start, goal, label, *, return_route=False):
        self._recheck(traj,start,goal,return_route=return_route)
        result_future=self._send(traj)
        duration=traj.points[-1].time_from_start.sec+traj.points[-1].time_from_start.nanosec/1e9
        started_at = time.monotonic()
        deadline=started_at+min(3600,max(120,duration*40+60))
        last_progress_log = started_at
        self.get_logger().info(
            f'{label}: motion action accepted; nominal time={duration:.1f}s. '
            'At a reduced pendant speed the physical duration may be many times longer.')
        while rclpy.ok() and not result_future.done() and time.monotonic()<deadline:
            self.spin(.05)
            self.require_operational()
            now = time.monotonic()
            if now-last_progress_log >= 15.0:
                # Report only directly measured joint error and elapsed time.
                # Not an ETA: the path may be nonmonotonic, and speed scaling varies.
                measured=self.actual_joints()
                remaining=maxdiff(measured,goal)
                self.get_logger().info(
                    f'{label} LIVE STATUS: elapsed={now-started_at:.0f}s; '
                    f'max joint error to target={remaining:.3f}rad; '
                    'awaiting action result. Continue direct supervision.')
                last_progress_log=now
        if not result_future.done():
            raise RuntimeError(f'{label} action timeout: cancellation required, stop NOT confirmed')
        result=self._future(result_future,.5,label)
        self.goal_handle=None
        if result.status!=GoalStatus.STATUS_SUCCEEDED or result.result.error_code!=0:
            raise RuntimeError(f'{label} action failure (status={result.status}, code={result.result.error_code})')
        stopped=self._wait_stable()
        error=maxdiff(stopped,goal)
        if error>START_TOL:
            raise RuntimeError(f'{label} target error {error:.4f} > {START_TOL:.3f} rad')
        self.get_logger().info(f'{label} PASS: final max joint error {error:.4f}rad, stationary confirmed')
        return stopped

    def _cancel_mid_motion(self,traj,states):
        self.require_operational(stable=True)
        result_future=self._send(traj)
        nominal=traj.points[-1].time_from_start.sec + traj.points[-1].time_from_start.nanosec/1e9
        deadline=time.monotonic()+min(3600,max(180,nominal*40+60))
        while rclpy.ok() and time.monotonic()<deadline:
            self.spin(.05)
            self.require_operational()
            observed=self.actual_joints()
            progress,departure=path_fraction(states,observed)
            if departure > .035:
                raise RuntimeError(f'Unexpected motion away from RRT path ({departure:.3f} joint-rad); cancel requested')
            if result_future.done():
                raise RuntimeError('UR5 reached goal before cancel trigger; do not simulate a stop')
            if progress >= STOP_TRIGGER:
                if progress>STOP_PROGRESS_MAX:
                    raise RuntimeError('Stop progress exceeded reviewed range; cancel requested')
                self.get_logger().warn(f'VIRTUAL EVENT at observed trajectory progress {progress:.1%}: REQUESTING CANCEL')
                cancel=self._future(self.goal_handle.cancel_goal_async(),10.,'trajectory cancellation')
                if cancel.return_code!=0 or not cancel.goals_canceling:
                    raise RuntimeError('Controller did not acknowledge cancellation; do NOT assume robot stopped')
                end=self._future(result_future,30.,'canceled trajectory result')
                if end.status!=GoalStatus.STATUS_CANCELED:
                    raise RuntimeError(f'Action canceled request not confirmed in result (status={end.status})')
                self.goal_handle=None
                stopped=self._wait_stable(seconds=2.)
                progress,departure=path_fraction(states,stopped)
                if progress<.15 or progress>STOP_PROGRESS_MAX or departure>.035:
                    raise RuntimeError(f'Stopped off approved path (progress={progress:.2%}, departure={departure:.3f})')
                self.get_logger().info('REAL UR5 STOP CONFIRMED: controller canceled + measured stationary')
                return stopped
        raise RuntimeError('Stop trigger timeout: cancel will be requested, physical stop not assumed')

    def _search_goal_and_blocker(self, sim_start):
        # The mock selected from these full-size offsets, not 0.05-rad wrist motion.
        for idx,goal in mock_goal_candidates(sim_start,1.0):
            if any(abs(v)>4.5 for v in goal.values()) or not self.is_valid(goal):
                continue
            try:
                candidate,states=self.plan(sim_start,goal,time_budget=10.)
                traj,states=self._prepare(candidate,sim_start,goal,f'ORIGINAL GOAL #{idx}')
                # Approximate the intended pre-cancel pose; exact actual stop is checked later.
                predicted_stop=sample_at_fraction(states,STOP_TRIGGER)
                blocker,_,_=self.select_blocker(states,goal,predicted_stop,sim_start)
                self.get_logger().info(f'ORIGINAL SIM GOAL #{idx}; blocker link={blocker["link"]}, '
                                       f'size={blocker["size_m"]:.3f}m, '
                                       f'fraction={blocker["lookahead_fraction"]:.2f}')
                return idx,goal,traj,states,blocker
            except (ValueError, RuntimeError) as err:
                self.get_logger().warn(f'Mock goal #{idx} rejected by real-scene checks: {str(err)[:150]}')
        raise RuntimeError('No full-size mock goal is valid AND replannable in the actual scene. No motion.')

    # ------------------------------------------------------------------
    # v0.2 post-stop replanning: categorized evaluation + optimization
    # ------------------------------------------------------------------
    def _fk_proxy(self, q, center, size):
        """Min distance of PROXY_LINKS origins to the box (one FK call). NOT body clearance."""
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = list(PROXY_LINKS)
        req.robot_state = self.robot_state(q)
        ans = self.call(self.fk_srv, req)
        if (ans.error_code.val != 1 or len(ans.pose_stamped) != len(PROXY_LINKS)
                or set(ans.fk_link_names) != set(PROXY_LINKS)):
            raise RuntimeError(f'MoveIt FK failed for proxy links (code {ans.error_code.val})')
        return min(_box_origin_proxy((p.pose.position.x, p.pose.position.y, p.pose.position.z),
                                     center, size) for p in ans.pose_stamped)

    def _proxy_metrics(self, states, center, size):
        # Original simulation's 41-point FK-origin-to-box proxy. NOT body geometry.
        proximity = [self._fk_proxy(sample_at_fraction(states, k / 40.), center, size)
                     for k in range(41)]
        return ropt.proxy_metrics(proximity)

    def _request_plan(self, start, goal, time_budget=REPLAN_TIME_BUDGET_S):
        """Same MoveIt request as scenario.plan(); returns the JointTrajectory.

        A MoveIt failure (including a ValidateSolution rejection inside
        move_group, which is reported as an error code) is a 'planner'
        rejection and is NEVER repaired or reused."""
        if not self.is_valid(start) or not self.is_valid(goal):
            raise RuntimeError('Start or goal collision/invalid in current MoveIt scene')
        req = GetMotionPlan.Request()
        m = req.motion_plan_request
        m.group_name = 'ur_manipulator'
        m.pipeline_id = 'ompl'
        m.planner_id = REPLAN_PLANNER_ID
        m.allowed_planning_time = float(time_budget)
        m.num_planning_attempts = 3
        m.max_velocity_scaling_factor = .015
        m.max_acceleration_scaling_factor = .015
        m.start_state = self.robot_state(start)
        m.goal_constraints = [_goal_constraints(goal)]
        try:
            response = self.call(self.plan_client, req,
                                 timeout=max(20., time_budget * 3 + 5)).motion_plan_response
        except RuntimeError as exc:
            raise CandidateRejected('planner', f'planning service: {exc}', code='service')
        code = int(response.error_code.val)
        if code != 1:
            raise CandidateRejected('planner', f'RRTConnect failed: MoveIt code {code} '
                                    f'({MOVEIT_CODES.get(code, "?")}); see move_group log '
                                    '(e.g. "Computed path is not valid")', code=code)
        traj = response.trajectory.joint_trajectory
        if len(traj.points) < 2 or set(traj.joint_names) != set(JOINTS):
            raise CandidateRejected('planner', 'MoveIt returned malformed trajectory', code='malformed')
        return traj

    def _seed_states(self, traj, start, goal):
        """Dense MoveIt validity of a successful plan, WITHOUT the 6.5 rad
        envelope: an over-long but collision-free path is still a valid seed
        for shortening (the shortened path faces every limit again)."""
        try:
            states = _states_from_trajectory(traj)
        except (RuntimeError, ValueError) as exc:
            raise CandidateRejected('local_validation', f'trajectory resampling: {exc}')
        if maxdiff(states[0], start) > .010 or maxdiff(states[-1], goal) > .015:
            raise CandidateRejected('local_validation', 'plan start/end differs from requested state')
        for i, q in enumerate(states):
            if not self.is_valid(q):
                raise CandidateRejected('local_collision', f'collision state in planned path sample {i}')
        return states

    def _evaluate(self, traj, stopped, goal, blocker, direct, label):
        """Full acceptance chain for ONE trajectory (raw or optimized).

        Identical steps and thresholds to v2 (_prepare + gates), split so
        that each failure is attributed to exactly one category."""
        try:
            retime_small_return_trajectory(traj)
            check_return_trajectory_timing(traj)
        except RuntimeError as exc:
            raise CandidateRejected('timing', str(exc))
        try:
            states = self.validate_path(traj, stopped, goal)
        except ValueError as exc:
            cat = 'length_abs' if 'length too high' in str(exc) else 'envelope_departure'
            raise CandidateRejected(cat, str(exc))
        except RuntimeError as exc:
            cat = 'local_collision' if 'Collision state' in str(exc) else 'local_validation'
            raise CandidateRejected(cat, str(exc))
        try:
            self.check_upper_path(states, label)
        except RuntimeError as exc:
            raise CandidateRejected('fk_unavailable' if 'FK failed' in str(exc) else 'workspace', str(exc))
        L = length(states)  # same L1 joint-rad metric as hardware envelope
        seconds = _trajectory_seconds(traj)
        reasons = ropt.length_gate_reasons(L, direct, seconds, max_abs=MAX_REPLAN_JOINT_LENGTH,
                                           max_ratio=MAX_REPLAN_TO_DIRECT_RATIO,
                                           max_duration=MAX_REPLAN_DURATION_S)
        if reasons:
            raise CandidateRejected(reasons[0], f'path={L:.2f}rad, direct={direct:.2f}rad, '
                                    f'ratio={L / direct:.2f}, planned={seconds:.1f}s',
                                    length=L, duration=seconds, all=reasons)
        try:
            m = self._proxy_metrics(states, blocker['center_m'], float(blocker['size_m']))
        except RuntimeError as exc:
            raise CandidateRejected('fk_unavailable', str(exc))
        reasons = ropt.proxy_gate_reasons(m, min_start=MOCK_MIN_START_FK_PROXY_M,
                                          min_early=MOCK_MIN_EARLY_FK_PROXY_M,
                                          min_path=MOCK_MIN_PATH_FK_PROXY_M,
                                          min_gain=MOCK_MIN_EARLY_GAIN_M,
                                          max_dip=MOCK_MAX_EARLY_DIP_M)
        if reasons:
            raise CandidateRejected(reasons[0], 'mock early-escape/FK-proxy gate '
                                    f'(start={m["initial"]:.3f}, min={m["minimum"]:.3f}, '
                                    f'gain={m["early_gain"]:.3f}, dip={m["early_dip"]:.3f} m)',
                                    length=L, duration=seconds, minimum=m['minimum'], all=reasons)
        return dict(trajectory=traj, states=states, length=L, duration=seconds,
                    minimum=m['minimum'], turning=_joint_turning(states),
                    signature=[sample_at_fraction(states, k / 10.) for k in range(11)])

    @staticmethod
    def _trajectory_from_samples(samples):
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        for t, q, qd, qdd in samples:
            pt = JointTrajectoryPoint()
            pt.positions = [float(q[n]) for n in JOINTS]
            pt.velocities = [float(qd[n]) for n in JOINTS]
            pt.accelerations = [float(qdd[n]) for n in JOINTS]
            ns = int(round(t * 1e9))
            pt.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
            traj.points.append(pt)
        return traj

    def _optimize_seed(self, seed_states, stopped, goal, blocker, direct, label):
        """Shorten a collision-free seed; return (best accepted candidate|None, notes)."""
        center, size = blocker['center_m'], float(blocker['size_m'])
        try:
            seed_min = min(self._fk_proxy(sample_at_fraction(seed_states, k / 40.), center, size)
                           for k in range(41))
        except RuntimeError as exc:
            return None, [f'opt:fk_unavailable ({exc})']
        floor = ropt.optimized_proxy_floor(seed_min, MOCK_MIN_PATH_FK_PROXY_M)
        notes, best = [], None
        for pf in ropt.DEFAULT_PROTECT_FRACTIONS:
            checker = ropt.SegmentChecker(
                self.is_valid, clearance=lambda q: self._fk_proxy(q, center, size),
                clearance_floor=floor, call_budget=OPT_CALL_BUDGET)
            t0 = time.monotonic()
            try:
                vertices = ropt.optimize_polyline(seed_states, checker, protect_fraction=pf)
                traj = self._trajectory_from_samples(ropt.time_parameterize(vertices))
                cand = self._evaluate(traj, stopped, goal, blocker, direct, f'{label} OPT pf={pf:.2f}')
            except ropt.OptimizationBudgetExceeded:
                notes.append(f'opt:budget pf={pf:.2f}')
                continue
            except ropt.InputPathInvalid as exc:
                notes.append(f'opt:seed_sliver pf={pf:.2f} ({exc})')
                continue
            except CandidateRejected as exc:
                notes.append(f'opt:{exc.category} pf={pf:.2f} {str(exc)[:120]}')
                continue
            except (RuntimeError, ValueError) as exc:
                # e.g. a MoveIt service timeout during checking: drop this
                # proposal only; the unmodified candidate is unaffected.
                notes.append(f'opt:error pf={pf:.2f} {type(exc).__name__}: {str(exc)[:120]}')
                continue
            finally:
                spent = time.monotonic() - t0
            cand.update(optimized=True, protect_fraction=pf, vertices=len(vertices),
                        opt_calls=checker.calls, opt_seconds=spent, proxy_floor=floor)
            notes.append(f'opt:ok pf={pf:.2f} {cand["length"]:.2f}rad/{cand["duration"]:.1f}s '
                         f'{len(vertices)} vertices, {checker.calls} checks, {spent:.1f}s')
            if best is None or (cand['length'], cand['duration']) < (best['length'], best['duration']):
                best = cand
        return best, notes

    def _replan_search(self, stopped, goal, blocker, *, guard, optimize=True,
                       max_attempts=MAX_REPLAN_ATTEMPTS, label='POST-STOP'):
        """Generate, optimize, gate and rank candidates.  Returns (selected|None, report).

        `guard()` runs before every attempt and must raise to abort (e.g. robot
        moved).  Candidate failures never abort; they are tallied."""
        direct = sum(abs(float(goal[n]) - float(stopped[n])) for n in JOINTS)
        if direct < .02:
            raise RuntimeError('Stopped pose already at goal; not executing a replan')
        tally, codes = Counter(), Counter()
        candidates, attempts_log = [], []
        started = time.monotonic()
        self.get_logger().info(
            f'{label} SEARCH: up to {max_attempts} RRTConnect attempts, stop after '
            f'{REQUIRED_ELIGIBLE} eligible (>= {MIN_REPLAN_ATTEMPTS} attempts); '
            f'optimization={"ON" if optimize else "OFF (v2 baseline)"}; direct L1={direct:.2f}rad, '
            f'effective length limit={min(MAX_REPLAN_JOINT_LENGTH, MAX_REPLAN_TO_DIRECT_RATIO * direct):.2f}rad, '
            f'effective duration limit={min(MAX_REPLAN_DURATION_S, MAX_RETURN_DURATION):.0f}s')
        for attempt in range(1, max_attempts + 1):
            done = len(attempts_log)  # every attempt appends exactly one entry
            # Simulation stop rule (search_policy.should_stop_search), checked
            # after EVERY attempt, not only after a successful one.
            if done >= MIN_REPLAN_ATTEMPTS and len(candidates) >= REQUIRED_ELIGIBLE:
                break
            if done >= MIN_REPLAN_ATTEMPTS and time.monotonic() - started > REPLAN_SEARCH_BUDGET_S:
                self.get_logger().warn(f'{label}: search time budget used; ranking what exists')
                break
            guard()
            entry = dict(attempt=attempt)
            chosen = None
            try:
                traj = self._request_plan(stopped, goal)
                seed = self._seed_states(traj, stopped, goal)
                entry['seed_length'] = length(seed)
                excess = ropt.excursion_breakdown(seed, stopped, goal)
                entry['seed_excursion'] = {n: round(v, 3) for n, v in excess.items()}
                worst = sorted(excess.items(), key=lambda kv: -kv[1])[:2]
                self.get_logger().info(
                    f'{label} #{attempt}: MoveIt seed {entry["seed_length"]:.2f}rad L1 '
                    f'(direct {direct:.2f}); largest excess travel: '
                    + ', '.join(f'{n}={v:.2f}' for n, v in worst))
            except CandidateRejected as exc:
                tally[f'raw:{exc.category}'] += 1
                if exc.category == 'planner':
                    codes[str(exc.info.get('code'))] += 1
                entry['raw'] = exc.category
                self.get_logger().warn(f'{label} #{attempt} rejected: {exc}')
                attempts_log.append(entry)
                continue
            # 1) the unmodified MoveIt trajectory, exactly as v2 judged it
            try:
                chosen = self._evaluate(traj, stopped, goal, blocker, direct, f'{label} RRT #{attempt}')
                chosen['optimized'] = False
                entry['raw'] = 'eligible'
                tally['raw:eligible'] += 1
            except CandidateRejected as exc:
                entry['raw'] = exc.category
                tally[f'raw:{exc.category}'] += 1
                self.get_logger().info(f'{label} #{attempt} unmodified candidate rejected: {exc}')
            # 2) collision-checked shortening of the same seed
            if optimize:
                best, notes = self._optimize_seed(seed, stopped, goal, blocker, direct, f'{label} #{attempt}')
                entry['opt_notes'] = notes
                for note in notes:
                    tally[note.split()[0]] += 1
                    self.get_logger().info(f'{label} #{attempt} {note}')
                if best is not None and (chosen is None or
                                         (best['length'], best['duration']) < (chosen['length'], chosen['duration'])):
                    chosen = best
            if chosen is None:
                attempts_log.append(entry)
                continue
            if any(max(sum(abs(float(a[n]) - float(b[n])) for n in JOINTS)
                       for a, b in zip(chosen['signature'], old['signature'])) < .025
                   for old in candidates):
                tally['duplicate'] += 1
                entry['chosen'] = 'duplicate'
                self.get_logger().info(f'{label} #{attempt}: similar to prior route; skip')
                attempts_log.append(entry)
                continue
            chosen['attempt'] = attempt
            candidates.append(chosen)
            entry['chosen'] = dict(optimized=chosen['optimized'], length=chosen['length'],
                                   duration=chosen['duration'], minimum=chosen['minimum'])
            attempts_log.append(entry)
            self.get_logger().info(
                f'REPLAN ELIGIBLE #{attempt} ({"optimized" if chosen["optimized"] else "unmodified"}): '
                f'length={chosen["length"]:.2f}rad duration={chosen["duration"]:.1f}s '
                f'FK-origin-min={chosen["minimum"]:.3f}m turning={chosen["turning"]:.2f}')
        attempt = len(attempts_log)
        report = dict(attempts=attempt, direct_l1=direct, optimize=bool(optimize),
                      tally=dict(tally), planner_codes=dict(codes),
                      seconds=time.monotonic() - started, attempts_log=attempts_log)
        summary = ', '.join(f'{k}={v}' for k, v in sorted(tally.items()))
        self.get_logger().info(f'{label} SEARCH SUMMARY after {attempt} attempts '
                               f'({report["seconds"]:.0f}s): {summary}; MoveIt codes={dict(codes)}')
        if not candidates:
            return None, report
        best_length = min(c['length'] for c in candidates)
        selected = min(candidates, key=lambda c: (_rank(c, best_length), c['length']))
        report['selected'] = dict(attempt=selected['attempt'], optimized=selected['optimized'],
                                  length=selected['length'], duration=selected['duration'],
                                  minimum=selected['minimum'], cost=_rank(selected, best_length),
                                  eligible=len(candidates))
        self.get_logger().info(f'RANKED REPLAN PASS: {len(candidates)} eligible; '
                               f'{"optimized" if selected["optimized"] else "unmodified"} '
                               f'candidate from attempt {selected["attempt"]}; '
                               f'length={selected["length"]:.2f}rad, '
                               f'planned={selected["duration"]:.1f}s, '
                               f'FK-origin-min={selected["minimum"]:.3f}m, '
                               f'cost={_rank(selected, best_length):.3f}; no hardware motion yet')
        return selected, report

    def _write_record(self, path, record):
        """Diagnostic JSON for planning-only replay; failures here never stop the run."""
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(record, indent=1) + '\n')
            self.get_logger().info(f'Replan record written: {path}')
        except OSError as exc:
            self.get_logger().error(f'Could not write replan record {path}: {exc}')

    def experiment(self, args):
        self.min_z=args.min_z
        self.optimize_replans = not getattr(args, 'no_optimize', False)
        self.wait_extended_services()
        self.spin(2.0)
        self.require_real_robot()
        self.require_operational(stable=True)
        # Prior Ctrl+C cleanup may have left a stale virtual obstacle in MoveIt.
        # Do not auto-delete unknown scene objects or plan a return through them.
        if VIRTUAL_BOX in self.objects():
            raise RuntimeError('Stale virtual box remains from prior run. No motion; '
                               'clear the scene only after operator review.')
        live=self.actual_joints()
        chosen, sim_start=self.choose_original_start(args.start)
        self.get_logger().warn(f'Original simulation START = {chosen}; largest initial joint distance = {maxdiff(live,sim_start):.3f}rad')
        if not self.is_valid(live):
            raise RuntimeError('Live real robot in invalid MoveIt state')

        # First, the original simulation START is reached via real, collision-checked motion.
        if maxdiff(live,sim_start)>START_TOL:
            self.return_route_preview=True
            try:
                route,_=self.plan(live,sim_start,time_budget=16.)
                trajectory,_=self._prepare(route,live,sim_start,'RETURN TO ORIGINAL SIM START')
            finally:
                self.return_route_preview=False
            self.publish_plan(trajectory,live)
            _confirmation('STAGE 1: REAL UR5 -> ORIGINAL SIM START', 'MOVE TO SIM START')
            self._move_to(trajectory,live,sim_start,'MOVE TO SIM START',return_route=True)
        else:
            self.get_logger().info('UR5 already within 0.020rad of original simulation start; no initialization motion necessary')

        self._wait_stable()
        measured=self.actual_joints()
        if maxdiff(measured,sim_start)>START_TOL:
            raise RuntimeError('Not within ±0.020rad of original mock start after initialization')
        self.get_logger().info('ORIGINAL SIM START VERIFIED; full-size original simulation goal search begins')

        # Use MEASURED physical start, never a stale/fake sim joint_state.
        idx,goal,trajectory,states,blocker=self._search_goal_and_blocker(measured)
        self.publish_plan(trajectory,measured)
        _confirmation(f'STAGE 2: ORIGINAL SIM GOAL #{idx}; virtual obstacle and cancel after ~22% progress',
                      'RUN ORIGINAL SIM ON UR5')
        self._recheck(trajectory,measured,goal)
        stopped=self._cancel_mid_motion(trajectory,states)

        # Virtual planning-scene obstacle only, introduced AFTER the confirmed physical stop.
        self.virtual_box(blocker['center_m'],blocker['size_m'])
        if not self.is_valid(stopped) or not self.is_valid(goal):
            raise RuntimeError('Virtual obstacle collides with physical stopped state or goal: do not continue')
        if all(self.is_valid(q) for q in states[len(states)//3:]):
            raise RuntimeError('Virtual obstacle fails to block original path in live scene')

        # Record the exact post-stop planning problem for planning-only replay
        # (ros2 run ur5_sim_exact_real_run replan_offline --record <file>).
        record_path = REPLAN_RECORD_DIR / f'replan_{_utc_stamp()}.json'
        record = dict(schema='ur5_replan_record_v1', created_utc=datetime.now(timezone.utc).isoformat(),
                      start_selection=chosen, simulation_start=sim_start, measured_start=measured,
                      goal_index=idx, goal=goal, blocker=blocker, stopped=stopped,
                      stop_progress=path_fraction(states, stopped)[0],
                      original_path_states=_jsonable_states(states), joints=list(JOINTS),
                      warning='Planning-only diagnostic record. Not a motion authorization.')
        self._write_record(record_path, record)

        # POST-STOP RANKED REPLAN v0.2. Keep the original blocker, measured
        # stop, joint goal and ALL safety gates.  The robot must remain
        # stationary during all planning.
        def live_guard():
            self._wait_stable()
            if maxdiff(self.actual_joints(), stopped) > LIVE_DRIFT:
                raise RuntimeError('Physical UR5 moved during replan search; abort')
            if not self.is_valid(stopped) or not self.is_valid(goal):
                raise RuntimeError('Stopped state or goal collides with the original obstacle; abort')

        selected, report = self._replan_search(stopped, goal, blocker, guard=live_guard,
                                               optimize=self.optimize_replans)
        record['search'] = report
        self._write_record(record_path, record)
        if selected is None:
            raise RuntimeError('No short, fully validated, mock-clearance-qualified '
                               'path found; robot remains stopped. Rejections: '
                               + ', '.join(f'{k}={v}' for k, v in sorted(report['tally'].items())))
        alt_traj = selected['trajectory']
        # Verify nothing moved while the candidates were generated.
        self._wait_stable()
        if maxdiff(self.actual_joints(), stopped) > LIVE_DRIFT:
            raise RuntimeError('Robot state drifted during ranking; no continuation')
        if not self.is_valid(stopped) or not self.is_valid(goal):
            raise RuntimeError('Planning scene changed; replan not valid')
        # Recheck the exact chosen trajectory against the unchanged scene.
        final_states = self.validate_path(alt_traj, stopped, goal)
        self.check_upper_path(final_states, 'FINAL RANKED REPLAN VALIDATION')
        check_return_trajectory_timing(alt_traj)
        self.publish_plan(alt_traj,stopped)
        self.get_logger().info('REPLAN PASS, real robot stationary; new path published in RViz')
        if selected['optimized']:
            self.get_logger().warn(
                f'Selected path is a collision-checked SHORTENED RRTConnect path with '
                f'{selected.get("vertices", "?")} straight joint-space segments; the robot '
                'comes to rest at each segment junction. Review it in RViz before approving.')
        _confirmation('STAGE 3: CONTINUE REAL UR5 ALONG REPLANNED PATH', 'CONTINUE REPLANNED PATH')
        self._move_to(alt_traj,stopped,goal,'REAL SIM REPLAY FINISH')
        self.get_logger().info('ORIGINAL SIMULATION REPLAY: REAL UR5 reached goal after cancel + virtual obstacle + replanning')


def main():
    parser=argparse.ArgumentParser(description='Supervised real-UR5 original simulation start/goal + virtual obstacle + cancel/replan/continue')
    parser.add_argument('--execute',action='store_true',help='Required; allows real motion after operator confirmations')
    parser.add_argument('--start',choices=('auto','bent-sim','real-snapshot'),default='auto',
                        help='auto: nearest valid of the two original poses (hardware only). For exact mock replay use bent-sim.')
    parser.add_argument('--min-z',type=float,default=0.)
    parser.add_argument('--no-optimize', action='store_true',
                        help='v2 baseline: rank unmodified RRTConnect candidates only (comparison)')
    args=parser.parse_args()
    if not args.execute:
        raise SystemExit('Not a preview tool. Use --execute for supervised real-UR5 experiment.')
    if os.environ.get('UR5_EXACT_SIM_REAL_ACK')!='YES':
        raise SystemExit('Set UR5_EXACT_SIM_REAL_ACK=YES to acknowledge REAL motion; physical operator confirmation still required.')
    if not 0 <= args.min_z <= 1.2 or not math.isfinite(args.min_z):
        raise SystemExit('Invalid --min-z')
    rclpy.init()
    node=OriginalSimRealRunner()
    failed=False
    try:
        node.experiment(args)
    except (Exception,KeyboardInterrupt) as err:
        node.get_logger().error(f'REAL EXPERIMENT HALTED: {type(err).__name__}: {err}')
        failed=True
    finally:
        if node.goal_handle is not None:
            node.get_logger().error('Active real-UR5 action on exit: requesting cancellation. This is NOT a verified physical stop.')
            node.request_cancel()
            node.get_logger().warn('Check robot on pendant; use emergency stop if unsafe. NEVER presume software cancellation guarantees stopping.')
        if node.virtual_inserted:
            try:
                node.virtual_box(None)
            except Exception as e:
                node.get_logger().error(f'Could not remove virtual scene object: {e}')
                failed=True
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        raise SystemExit(1)

if __name__=='__main__':
    main()
