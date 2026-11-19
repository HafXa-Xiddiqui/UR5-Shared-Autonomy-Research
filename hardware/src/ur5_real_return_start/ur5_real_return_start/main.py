"""Real UR5: return from measured joints to an UNMODIFIED previously frozen target.

Default: read-only plan/preview. Physical motion needs a reviewed saved plan,
explicit --execute, revalidated ROS state, and local operator confirmation.
Not a safety-rated controller and not autonomous obstacle avoidance.
"""
import argparse
import hashlib
import json
import math
import os
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from moveit_msgs.msg import Constraints, DisplayTrajectory, JointConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan, GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from ur_dashboard_msgs.msg import SafetyMode

JOINTS = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
# This package NEVER targets the mock hardware starting configuration. A local
# candidate file freezes an explicitly chosen small offset from measured real joints.
DEFAULT_PLAN_FILE = Path.home() / 'ur5_reactive_ws' / 'real_return_to_start_plan.json'
DEFAULT_TARGET_FILE = Path.home() / 'ur5_reactive_ws' / 'real_start_candidate.json'
MAX_DELTA = 0.12  # rad; first real test intentionally limited to a tiny joint change
MAX_OFFSET = 0.10  # rad; single-joint target offset requested explicitly by operator
MAX_TRAJECTORY_ENVELOPE = 0.18  # rad from reference joint configuration, any joint
MAX_TRAJECTORY_LENGTH = 0.40  # sum of absolute incremental joint changes, radians
MAX_START_DRIFT = 0.025  # rad between target creation and subsequent plan/execute
VELOCITY_SCALING = 0.015
ACCELERATION_SCALING = 0.015
# Real-hardware return movement: timing requirements are ADDITIONAL to the
# unchanged collision, joint-envelope, start/goal and operator interlocks.
MIN_RETURN_DURATION = 6.0            # s, minimum controller trajectory duration
MAX_RETURN_DURATION = 120.0          # s, refuse pathological trajectories
RETURN_MAX_WAYPOINT_SPEED = 0.04    # rad/s, MoveIt velocity fields after retiming
RETURN_MAX_WAYPOINT_ACCEL = 0.12    # rad/s^2, acceleration fields after retiming
RETURN_MAX_SEGMENT_SPEED = 0.03     # rad/s, max per-joint chord rate
TRAJECTORY_CONTROLLER = 'scaled_joint_trajectory_controller'
MOTION_CONTROLLERS = {
    'scaled_joint_trajectory_controller', 'joint_trajectory_controller',
    'passthrough_trajectory_controller', 'forward_position_controller',
    'forward_velocity_controller', 'forward_effort_controller',
    'force_mode_controller',
}


def max_joint_difference(a, b):
    return max(abs(a[n]-b[n]) for n in JOINTS)


def resample_joint_trajectory(traj, max_step=0.03):
    """Sample full robot joint positions with no more than max_step per segment."""
    names = list(traj.joint_names)
    if len(names) != len(JOINTS) or set(names) != set(JOINTS):
        raise RuntimeError(f'Unexpected trajectory joint list: {names}')
    if len(traj.points) < 2:
        raise RuntimeError('MoveIt trajectory has fewer than 2 points')
    previous = None
    for point in traj.points:
        if len(point.positions) != 6:
            raise RuntimeError('MoveIt trajectory point missing joint positions')
        current = {n: float(point.positions[names.index(n)]) for n in JOINTS}
        if not all(math.isfinite(x) for x in current.values()):
            raise RuntimeError('Nonfinite trajectory positions')
        if previous is None:
            yield current
        else:
            segments = max(1, math.ceil(max_joint_difference(current, previous)/max_step))
            for k in range(1, segments+1):
                t = k/segments
                yield {n: previous[n]*(1-t)+current[n]*t for n in JOINTS}
        previous = current


def check_return_trajectory_timing(traj):
    """Validate conservative time law for a small real-robot initialization path.

    This is a software sanity check, NOT a controller-level safety limit.
    Real execution requires manual cell review and physical supervision.
    """
    if len(traj.points) < 2 or set(traj.joint_names) != set(JOINTS):
        raise RuntimeError('Return timing check: unexpected trajectory')
    previous_t = None
    previous_positions = None
    max_speed = max_accel = max_chord_rate = 0.0
    for idx, pt in enumerate(traj.points):
        if len(pt.positions) != len(JOINTS):
            raise RuntimeError('Return timing check: malformed joint positions')
        time_s = float(pt.time_from_start.sec) + 1e-9 * float(pt.time_from_start.nanosec)
        if not math.isfinite(time_s) or time_s < 0.0:
            raise RuntimeError('Return timing check: invalid timestamp')
        if previous_t is not None:
            dt = time_s - previous_t
            if dt <= 1e-7:
                raise RuntimeError('Return timing check: non-increasing timestamps')
            max_chord_rate = max(max_chord_rate,
                                 max(abs(a-b)/dt for a,b in zip(pt.positions,previous_positions)))
        previous_t = time_s
        previous_positions = pt.positions
        for field, measure in ((pt.velocities, 'velocity'), (pt.accelerations, 'acceleration')):
            if len(field) not in (0, len(JOINTS)) or any(not math.isfinite(v) for v in field):
                raise RuntimeError(f'Return timing check: malformed {measure} fields')
        if pt.velocities:
            max_speed = max(max_speed, max(abs(v) for v in pt.velocities))
        if pt.accelerations:
            max_accel = max(max_accel, max(abs(a) for a in pt.accelerations))
    if previous_t < MIN_RETURN_DURATION-1e-8 or previous_t > MAX_RETURN_DURATION:
        raise RuntimeError(f'Return timing {previous_t:.3f}s outside '
                           f'[{MIN_RETURN_DURATION:.1f}, {MAX_RETURN_DURATION:.1f}]s')
    if max_speed > RETURN_MAX_WAYPOINT_SPEED + 1e-6:
        raise RuntimeError(f'Return waypoint velocity {max_speed:.4f}rad/s exceeds limit')
    if max_accel > RETURN_MAX_WAYPOINT_ACCEL + 1e-6:
        raise RuntimeError(f'Return waypoint acceleration {max_accel:.4f}rad/s² exceeds limit')
    if max_chord_rate > RETURN_MAX_SEGMENT_SPEED + 1e-6:
        raise RuntimeError(f'Return segment joint rate {max_chord_rate:.4f}rad/s exceeds limit')
    return previous_t, max_speed, max_accel, max_chord_rate


def retime_small_return_trajectory(traj):
    """Uniformly stretch a small MoveIt trajectory WITHOUT changing joint positions.

    Slows velocity by k and acceleration by k², preserving the source timing
    relationships and geometry.  Does not reinterpret servo/controller speed.
    Applied ONLY while preparing a new PLAN-ONLY preview, never silently at --execute.
    """
    if len(traj.points) < 2 or set(traj.joint_names) != set(JOINTS):
        raise RuntimeError('Retime: malformed source trajectory')
    times=[]
    last_pos=None
    last_t=None
    max_vel=max_accel=max_chord_rate=0.0
    for pt in traj.points:
        if len(pt.positions) != 6 or any(not math.isfinite(x) for x in pt.positions):
            raise RuntimeError('Retime: invalid joint position')
        t = float(pt.time_from_start.sec) + 1e-9*float(pt.time_from_start.nanosec)
        if not math.isfinite(t) or t < 0 or (last_t is not None and t-last_t <= 1e-7):
            raise RuntimeError('Retime: non-increasing or invalid MoveIt timestamps')
        if last_t is not None:
            max_chord_rate = max(max_chord_rate, max(abs(a-b)/(t-last_t)
                                  for a,b in zip(pt.positions,last_pos)))
        for field in (pt.velocities,pt.accelerations):
            if len(field) not in (0,6) or any(not math.isfinite(x) for x in field):
                raise RuntimeError('Retime: invalid derivative fields')
        if pt.velocities: max_vel=max(max_vel, max(abs(x) for x in pt.velocities))
        if pt.accelerations: max_accel=max(max_accel,max(abs(x) for x in pt.accelerations))
        times.append(t)
        last_t=t
        last_pos=pt.positions
    if times[-1] <= 0:
        raise RuntimeError('Retime: zero initial duration')
    scale = max(1.0, MIN_RETURN_DURATION/times[-1],
                max_vel/RETURN_MAX_WAYPOINT_SPEED,
                math.sqrt(max_accel/RETURN_MAX_WAYPOINT_ACCEL),
                max_chord_rate/RETURN_MAX_SEGMENT_SPEED)
    target_duration=times[-1]*scale
    if target_duration > MAX_RETURN_DURATION:
        raise RuntimeError(f'Retime: required duration {target_duration:.1f}s exceeds cap')
    old_duration=times[-1]
    old_positions=[tuple(pt.positions) for pt in traj.points]
    for pt, old_t in zip(traj.points,times):
        new_ns=int(round(old_t*scale*1e9))
        pt.time_from_start = Duration(sec=new_ns//10**9, nanosec=new_ns%10**9)
        if pt.velocities: pt.velocities=[float(v)/scale for v in pt.velocities]
        if pt.accelerations: pt.accelerations=[float(a)/(scale*scale) for a in pt.accelerations]
    if [tuple(pt.positions) for pt in traj.points] != old_positions:
        raise RuntimeError('Retime changed robot joint positions; refusing plan')
    updated=check_return_trajectory_timing(traj)
    return old_duration, updated[0], scale


class RealStart(Node):
    def __init__(self):
        super().__init__('ur5_real_return_start')
        self.joints = None
        self.joint_time = 0.0
        self.joint_velocities = None
        self.program_running = None
        self.program_time = 0.0
        self.safety_mode = None
        self.safety_time = 0.0
        self.goal_handle = None
        self.joint_sub = self.create_subscription(JointState, '/joint_states', self.joint_callback, 20)
        # UR GPIOController publishes safety mode AND program-running state only when
        # they change, using RELIABLE + TRANSIENT_LOCAL QoS. A VOLATILE subscriber
        # launched later can miss the last state indefinitely.
        latched_status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.program_sub = self.create_subscription(Bool, '/io_and_status_controller/robot_program_running',
                                                    self.program_callback, latched_status_qos)
        self.safety_sub = self.create_subscription(SafetyMode, '/io_and_status_controller/safety_mode',
                                                   self.safety_callback, latched_status_qos)
        self.hw = self.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
        self.controllers = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.state_valid = self.create_client(GetStateValidity, '/check_state_validity')
        self.action = ActionClient(self, FollowJointTrajectory,
                                   '/scaled_joint_trajectory_controller/follow_joint_trajectory')
        self.preview = self.create_publisher(DisplayTrajectory, '/display_planned_path',
                                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def joint_callback(self, msg):
        if len(msg.name) == len(msg.position) and set(JOINTS).issubset(msg.name):
            self.joints = {n: float(msg.position[msg.name.index(n)]) for n in JOINTS}
            self.joint_velocities = ({n: abs(float(msg.velocity[msg.name.index(n)])) for n in JOINTS}
                                     if len(msg.velocity) == len(msg.name) else None)
            self.joint_time = time.monotonic()

    def program_callback(self, msg):
        self.program_running = bool(msg.data)
        self.program_time = time.monotonic()

    def safety_callback(self, msg):
        self.safety_mode = int(msg.mode)
        self.safety_time = time.monotonic()

    def spin(self, duration):
        end = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, client, request, timeout=12.0):
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if future.done():
                if future.exception() is not None:
                    raise RuntimeError(f'{client.srv_name}: {future.exception()}')
                return future.result()
        raise RuntimeError(f'Service timeout: {client.srv_name}')

    def wait_services(self):
        for client in (self.hw, self.controllers, self.plan_client, self.state_valid):
            if not client.wait_for_service(timeout_sec=8.0):
                raise RuntimeError(f'ROS service missing: {client.srv_name}')

    def actual_joints(self):
        if self.joints is None or time.monotonic()-self.joint_time > 1.0:
            raise RuntimeError('No fresh real robot /joint_states; motion refused')
        q = dict(self.joints)
        if not all(math.isfinite(x) for x in q.values()):
            raise RuntimeError('Nonfinite measured joint position; refusing planning or movement')
        return q

    def require_real_robot(self):
        hw = self.call(self.hw, ListHardwareComponents.Request()).component
        plugins = [getattr(h, 'plugin_name', '') for h in hw]
        if not plugins or any('mock_components' in p or 'fake' in p.lower() for p in plugins):
            raise RuntimeError(f'MOCK or unknown hardware found: {plugins}. Refusing real motion.')
        if not any('ur_robot_driver/' in p or 'URPositionHardwareInterface' in p for p in plugins):
            raise RuntimeError(f'Expected UR robot hardware plugin, got: {plugins}. Refusing motion.')
        active = {x.name for x in self.call(self.controllers, ListControllers.Request()).controller
                  if x.state == 'active'}
        selected = active & MOTION_CONTROLLERS
        if selected != {TRAJECTORY_CONTROLLER}:
            raise RuntimeError(f'Expected ONLY {TRAJECTORY_CONTROLLER} for UR5 motion, got: {sorted(selected)}')
        self.get_logger().info(f'REAL HARDWARE CHECK PASS: {plugins}; controller={TRAJECTORY_CONTROLLER}')

    def require_operational(self, stable=False):
        self.actual_joints()
        # These two status topics publish on CHANGE, not periodically. Checking
        # message age against a 2-second 'freshness' threshold would reject normal,
        # stable operation. Instead require a received latched state, a present
        # publisher, and live joint feedback; process any subsequent state changes
        # throughout execution. This is diagnostic gating, NOT a safety-rated stop.
        if self.count_publishers('/io_and_status_controller/safety_mode') < 1:
            raise RuntimeError('Safety-mode publisher missing; refusing motion')
        if self.safety_mode != SafetyMode.NORMAL:
            raise RuntimeError(f'Robot safety mode is not NORMAL (mode={self.safety_mode}); refusing motion')
        if self.count_publishers('/io_and_status_controller/robot_program_running') < 1:
            raise RuntimeError('Robot-program publisher missing; refusing motion')
        if self.program_running is not True:
            raise RuntimeError(f'UR driver program not confirmed running: {self.program_running}')
        if stable:
            if self.joint_velocities is None:
                raise RuntimeError('Missing joint velocity feedback; cannot verify robot is stationary')
            if not all(math.isfinite(v) for v in self.joint_velocities.values()):
                raise RuntimeError('Nonfinite measured joint velocity; refusing movement')
            if max(self.joint_velocities.values()) > 0.025:
                raise RuntimeError(f'Robot not stationary: max joint speed {max(self.joint_velocities.values()):.4f} rad/s')

    @staticmethod
    def robot_state(q):
        msg = RobotState()
        msg.is_diff = True
        msg.joint_state.name = list(JOINTS)
        msg.joint_state.position = [float(q[n]) for n in JOINTS]
        return msg

    def is_valid(self, q):
        req = GetStateValidity.Request()
        req.group_name = 'ur_manipulator'
        req.robot_state = self.robot_state(q)
        resp = self.call(self.state_valid, req)
        return bool(resp.valid)

    def generate_plan(self, current, goal):
        diff = max_joint_difference(current, goal)
        self.get_logger().info(f'Measured start-to-target max joint change: {diff:.3f} rad; limit={MAX_DELTA:.3f}')
        for n in JOINTS:
            self.get_logger().info(f'  {n}: actual={current[n]:+.4f}, target={goal[n]:+.4f} rad')
        if diff > MAX_DELTA:
            raise RuntimeError('Target exceeds small-move limit for the first real UR5 test')
        if not self.is_valid(current) or not self.is_valid(goal):
            raise RuntimeError('Current or requested start pose invalid in MoveIt planning scene')
        req = GetMotionPlan.Request()
        r = req.motion_plan_request
        r.group_name = 'ur_manipulator'
        r.pipeline_id = 'ompl'
        r.planner_id = ''
        r.allowed_planning_time = 10.0
        r.num_planning_attempts = 3
        r.max_velocity_scaling_factor = VELOCITY_SCALING
        r.max_acceleration_scaling_factor = ACCELERATION_SCALING
        r.start_state = self.robot_state(current)
        constraints = Constraints()
        for n in JOINTS:
            c = JointConstraint()
            c.joint_name = n
            c.position = goal[n]
            c.tolerance_above = 0.01
            c.tolerance_below = 0.01
            c.weight = 1.0
            constraints.joint_constraints.append(c)
        r.goal_constraints = [constraints]
        response = self.call(self.plan_client, req, timeout=20.0).motion_plan_response
        traj = response.trajectory.joint_trajectory
        if response.error_code.val != 1:
            raise RuntimeError(f'MoveIt planning failed, error={response.error_code.val}')
        if set(traj.joint_names) != set(JOINTS) or len(traj.points) < 2:
            raise RuntimeError('MoveIt returned missing or unexpected trajectory')
        first = {n: float(traj.points[0].positions[list(traj.joint_names).index(n)]) for n in JOINTS}
        last = {n: float(traj.points[-1].positions[list(traj.joint_names).index(n)]) for n in JOINTS}
        if max_joint_difference(current, first) > 0.025:
            raise RuntimeError('Planning trajectory does not start at measured robot position')
        if max_joint_difference(goal, last) > 0.02:
            raise RuntimeError('Planning trajectory does not end at requested start pose')
        count = 0
        length = 0.0
        prior = None
        max_envelope = 0.0
        for sample in resample_joint_trajectory(traj, max_step=0.015):
            max_envelope = max(max_envelope, max_joint_difference(sample, current))
            if max_envelope > MAX_TRAJECTORY_ENVELOPE:
                raise RuntimeError(f'Planned trajectory swings too far from current position: {max_envelope:.3f}rad')
            if prior is not None:
                length += sum(abs(sample[n]-prior[n]) for n in JOINTS)
                if length > MAX_TRAJECTORY_LENGTH:
                    raise RuntimeError(f'Planned trajectory takes an excessive detour: {length:.3f}rad')
            if not self.is_valid(sample):
                raise RuntimeError(f'MoveIt path collision/invalid at sampled configuration #{count}')
            prior = sample
            count += 1
        times = [float(x.time_from_start.sec) + 1e-9*x.time_from_start.nanosec
                 for x in traj.points]
        if any(not math.isfinite(t) for t in times) or any(b <= a for a,b in zip(times,times[1:])) or times[-1] <= 0:
            raise RuntimeError('Invalid trajectory timing from MoveIt')
        self.get_logger().info(
            f'PLANNING PASS: {len(traj.points)} waypoints; {count} collision-checked samples; '
            f'max joint delta={diff:.3f}rad; path length={length:.3f}rad; '
            f'path max departure={max_envelope:.3f}rad; scaling={VELOCITY_SCALING:.0%}. '
            'Collision checks cover modeled objects only.')
        return response.trajectory, response.trajectory_start

    def show_plan(self, trajectory, start_state):
        msg = DisplayTrajectory()
        msg.model_id = 'ur5'
        msg.trajectory_start = start_state
        msg.trajectory = [trajectory]
        self.preview.publish(msg)
        self.spin(1.0)
        self.get_logger().info('Published planned motion on /display_planned_path for RViz preview.')

    def execute(self, trajectory, starting, goal):
        if not self.action.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Scaled trajectory action server unavailable')
        print('\nBEFORE YOU TYPE CONFIRMATION:', flush=True)
        print('  - Real UR5 workcell is clear; no people in the robot workspace.', flush=True)
        print('  - Correct physical UR5 calibration and collision model are loaded.', flush=True)
        print('  - You reviewed the exact saved return path in RViz and its swept physical workspace.', flush=True)
        print('  - UR pendant speed slider set to 5-10%; emergency stop accessible.', flush=True)
        print('  - You are present to supervise the entire motion.', flush=True)
        confirmation = input('Type exactly MOVE REAL UR5 to start motion (anything else cancels): ')
        if confirmation != 'MOVE REAL UR5':
            raise RuntimeError('Not confirmed; no real motion sent')
        self.spin(0.35)
        self.require_real_robot()
        self.require_operational(stable=True)
        if max_joint_difference(self.actual_joints(), starting) > 0.015:
            raise RuntimeError('Joint positions changed since preview; no motion sent')
        for sample in resample_joint_trajectory(trajectory.joint_trajectory):
            if not self.is_valid(sample):
                raise RuntimeError('Planning scene changed: sampled trajectory no longer valid')
        action_goal = FollowJointTrajectory.Goal()
        action_goal.trajectory = trajectory.joint_trajectory
        # Keep the six-joint target dictionary named `goal` for final verification.
        # Use the UR controller's configured path/goal tolerances.
        self.get_logger().warn('SENDING supervised REAL UR5 initialization trajectory now.')
        sent = self.action.send_goal_async(action_goal)
        while rclpy.ok() and not sent.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        handle = sent.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('UR trajectory controller rejected the goal')
        self.goal_handle = handle
        result_future = handle.get_result_async()
        duration = trajectory.joint_trajectory.points[-1].time_from_start
        plan_seconds = float(duration.sec) + float(duration.nanosec) * 1e-9
        # Low pendant speed scaling can stretch controller execution time considerably.
        deadline = time.monotonic() + max(90.0, min(900.0, plan_seconds * 40.0 + 45.0))
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                self.require_operational()
            except RuntimeError as e:
                self.get_logger().error(f'Safety/feedback concern: {e}; requesting goal cancel')
                self.request_cancel()
                raise
            if time.monotonic() > deadline:
                self.request_cancel()
                raise RuntimeError('Initialization motion timed out; cancellation requested')
        result = result_future.result()
        self.goal_handle = None
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError(f'Init trajectory unsuccessful: status={result.status}, '
                               f'code={result.result.error_code}, detail={result.result.error_string}')
        self.spin(0.25)
        error = max_joint_difference(self.actual_joints(), goal)
        if error > 0.020:
            raise RuntimeError(f'Action succeeded but measured goal error too high: {error:.4f}rad')
        self.get_logger().info(f'REAL START POSITION REACHED: max measured error={error:.4f}rad. '
                               'Initialization complete; obstacle avoidance NOT started.')

    def request_cancel(self):
        if self.goal_handle is None:
            return
        try:
            future = self.goal_handle.cancel_goal_async()
            end = time.monotonic() + 2.0
            while rclpy.ok() and not future.done() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)
        except Exception as e:
            self.get_logger().error(f'Action cancel request failed: {e}')
        self.goal_handle = None

    @staticmethod
    def _load_candidate(path):
        try:
            data = json.loads(path.read_text())
        except FileNotFoundError:
            raise RuntimeError(f'No start candidate found: {path}. Run --prepare first.')
        if data.get('schema') != 'ur5_real_nearby_start_v1' or data.get('joints') != list(JOINTS):
            raise RuntimeError('Candidate file is not a supported nearby UR5 start record')
        reference = data.get('reference', {})
        target = data.get('target', {})
        if set(reference) != set(JOINTS) or set(target) != set(JOINTS):
            raise RuntimeError('Candidate missing or extra joint names')
        reference = {n: float(reference[n]) for n in JOINTS}
        target = {n: float(target[n]) for n in JOINTS}
        if not all(math.isfinite(v) for v in list(reference.values())+list(target.values())):
            raise RuntimeError('Candidate contains nonfinite joints')
        if sum(abs(reference[n]-target[n]) > 1e-8 for n in JOINTS) != 1:
            raise RuntimeError('Expected exactly one changed joint in candidate')
        if max_joint_difference(reference, target) > MAX_OFFSET + 1e-8:
            raise RuntimeError('Candidate exceeds maximum allowed small offset')
        return reference, target, data

    @staticmethod
    def stored_trajectory(traj):
        jt = traj.joint_trajectory
        pts = []
        for pt in jt.points:
            pts.append({
                'positions': list(map(float, pt.positions)),
                'velocities': list(map(float, pt.velocities)),
                'accelerations': list(map(float, pt.accelerations)),
                'effort': list(map(float, pt.effort)),
                'time_ns': int(pt.time_from_start.sec) * 10**9 + int(pt.time_from_start.nanosec)
            })
        return {'joint_names': list(jt.joint_names), 'points': pts}

    @staticmethod
    def restore_trajectory(raw):
        if not isinstance(raw, dict) or set(raw) != {'joint_names', 'points'}:
            raise RuntimeError('Unexpected contents in saved trajectory')
        if len(raw['joint_names']) != 6 or set(raw['joint_names']) != set(JOINTS):
            raise RuntimeError('Saved plan joint names are invalid')
        if not isinstance(raw['points'], list) or len(raw['points']) < 2 or len(raw['points']) > 10000:
            raise RuntimeError('Saved plan contains invalid number of points')
        traj = JointTrajectory()
        traj.joint_names = list(raw['joint_names'])
        previous_ns = -1
        for val in raw['points']:
            if set(val) != {'positions', 'velocities', 'accelerations', 'effort', 'time_ns'}:
                raise RuntimeError('Saved trajectory point fields do not match')
            pt = JointTrajectoryPoint()
            for key in ('positions', 'velocities', 'accelerations', 'effort'):
                values = val[key]
                if not isinstance(values, list) or len(values) not in ((6,) if key == 'positions' else (0, 6)):
                    raise RuntimeError(f'Invalid saved trajectory {key}')
                data = [float(x) for x in values]
                if not all(math.isfinite(x) for x in data):
                    raise RuntimeError('Nonfinite trajectory data')
                setattr(pt, key, data)
            ns = val['time_ns']
            if not isinstance(ns, int) or ns < 0 or ns <= previous_ns:
                raise RuntimeError('Invalid or nonmonotonic saved trajectory time')
            previous_ns = ns
            pt.time_from_start = Duration(sec=ns//10**9, nanosec=ns%10**9)
            traj.points.append(pt)
        if previous_ns < 2_000_000_000:
            raise RuntimeError('Planned joint motion is too fast for this initial return (under 2 seconds)')
        return traj

    @staticmethod
    def load_original_target(path):
        # Validate its structure without replacing or rewriting this file.
        reference, target, data = RealStart._load_candidate(path)
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        return target, digest

    def validate_plan(self, trajectory, live_start, target):
        check_return_trajectory_timing(trajectory)
        if max_joint_difference(live_start, target) > MAX_DELTA:
            raise RuntimeError('Return move exceeds the 0.12 rad per-joint hard limit')
        if list(trajectory.joint_names) != list(JOINTS):
            # MoveIt may use a different valid ordering: all names are still checked below.
            if set(trajectory.joint_names) != set(JOINTS):
                raise RuntimeError('Trajectory contains unexpected joints')
        pts = list(resample_joint_trajectory(trajectory, max_step=0.015))
        if max_joint_difference(pts[0], live_start) > 0.015:
            raise RuntimeError('Stored path does not start from currently measured joints')
        if max_joint_difference(pts[-1], target) > 0.020:
            raise RuntimeError('Stored path does not end at original target')
        max_departure = max(max_joint_difference(q, live_start) for q in pts)
        if max_departure > MAX_TRAJECTORY_ENVELOPE:
            raise RuntimeError(f'Stored path swings too far from live pose ({max_departure:.4f} rad)')
        path_length = sum(sum(abs(p[n]-q[n]) for n in JOINTS)
                          for q, p in zip(pts, pts[1:]))
        if path_length > MAX_TRAJECTORY_LENGTH:
            raise RuntimeError(f'Stored trajectory detours too far ({path_length:.4f} rad)')
        for i, q in enumerate(pts):
            if not self.is_valid(q):
                raise RuntimeError(f'Stored path failed MoveIt sampled collision/state check at sample {i}')
        self.get_logger().info(f'RETURN PATH CHECK PASS: {len(pts)} sampled states, '
                               f'path length={path_length:.4f}rad; max departure={max_departure:.4f}rad.')
        return path_length

    def verify_stationary_target(self, target, seconds=1.1):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.spin(0.10)
            self.require_operational(stable=True)
            error = max_joint_difference(self.actual_joints(), target)
            if error > 0.020:
                raise RuntimeError(f'Verification error {error:.4f}rad exceeds 0.020rad tolerance')
        self.get_logger().info(f'VERIFY PASS: within +/-0.020 rad of original saved target '
                               f'and stationary for {seconds:.1f}s; no additional motion sent.')

    def run(self, args):
        self.wait_services()
        self.spin(2.5)
        self.require_real_robot()
        self.require_operational(stable=True)
        current = self.actual_joints()
        frozen_file = Path(args.file).expanduser().resolve()
        frozen_target, frozen_digest = self.load_original_target(frozen_file)
        plan_file = Path(args.plan_file).expanduser().resolve()
        self.get_logger().info(f'ORIGINAL TARGET (READ ONLY): {frozen_file}; SHA256={frozen_digest[:16]}...')
        for n in JOINTS:
            self.get_logger().info(f'  {n}: measured={current[n]:+.4f}, '
                                   f'ORIGINAL target={frozen_target[n]:+.4f}, '
                                   f'error={current[n]-frozen_target[n]:+.4f} rad')
        diff = max_joint_difference(current, frozen_target)
        self.get_logger().info(f'CURRENT TO ORIGINAL TARGET maximum error={diff:.4f}rad')
        if args.verify_only:
            self.verify_stationary_target(frozen_target)
            return
        if diff > MAX_DELTA:
            raise RuntimeError(f'Return distance {diff:.4f}rad too large for this constrained tool')
        if diff < 0.010:
            self.verify_stationary_target(frozen_target)
            self.get_logger().info('No motion is necessary; no trajectory sent.')
            return
        if not args.execute:
            if plan_file.exists():
                raise RuntimeError(f'Saved preview already exists: {plan_file}. '
                                   'Archive it with mv before producing a new one; '
                                   'the original target file must remain untouched.')
            robot_trajectory, start_state = self.generate_plan(current, frozen_target)
            jt = robot_trajectory.joint_trajectory
            old_duration, new_duration, factor = retime_small_return_trajectory(jt)
            self.get_logger().info(
                f'RETURN TIMING SAFE PREVIEW: original={old_duration:.3f}s, '
                f'retimed={new_duration:.3f}s, stretch={factor:.2f}x; '
                'same planned joint positions; velocity and acceleration reduced. '
                'This is NOT safety-rated motion control.')
            self.validate_plan(jt, current, frozen_target)
            self.restore_trajectory(self.stored_trajectory(robot_trajectory))
            self.show_plan(robot_trajectory, start_state)
            plan = {
                'schema': 'ur5_real_return_start_plan_v1',
                'created_utc': datetime.now(timezone.utc).isoformat(),
                'original_target_sha256': frozen_digest,
                'target': frozen_target,
                'measured_start': current,
                'trajectory': self.stored_trajectory(robot_trajectory),
                'notes': 'PLAN ONLY. No physical motion commanded. Operator must inspect RViz and workcell.'
            }
            plan_file.parent.mkdir(parents=True, exist_ok=True)
            with plan_file.open('x') as file:
                json.dump(plan, file, indent=2)
                file.write('\n')
            self.get_logger().info(f'RETURN PLAN-ONLY PASS: saved reviewed candidate at {plan_file}; '
                                   'NO MOTION SENT. Check path in RViz and physical cell before --execute.')
            return
        try:
            plan = json.loads(plan_file.read_text())
        except FileNotFoundError:
            raise RuntimeError(f'No reviewed return plan: {plan_file}. Run default plan-only mode first.')
        if plan.get('schema') != 'ur5_real_return_start_plan_v1':
            raise RuntimeError('Saved plan has unexpected schema')
        if plan.get('original_target_sha256') != frozen_digest:
            raise RuntimeError('Original target JSON has changed since planning: refusing motion')
        original_start = plan.get('measured_start', {})
        planned_target = plan.get('target', {})
        if set(original_start) != set(JOINTS) or set(planned_target) != set(JOINTS):
            raise RuntimeError('Incomplete saved plan joints')
        original_start = {n: float(original_start[n]) for n in JOINTS}
        planned_target = {n: float(planned_target[n]) for n in JOINTS}
        if not all(math.isfinite(v) for v in list(original_start.values())+list(planned_target.values())):
            raise RuntimeError('Nonfinite plan start/target')
        if max_joint_difference(planned_target, frozen_target) > 1e-8:
            raise RuntimeError('Saved plan has different target')
        start_drift = max_joint_difference(original_start, current)
        if start_drift > 0.010:
            raise RuntimeError(f'Robot moved {start_drift:.4f}rad since preview (>0.010rad). '
                               'Create and inspect a fresh plan; do not reuse this trajectory.')
        jt = self.restore_trajectory(plan['trajectory'])
        self.validate_plan(jt, current, frozen_target)
        from moveit_msgs.msg import RobotTrajectory
        robot_trajectory = RobotTrajectory()
        robot_trajectory.joint_trajectory = jt
        self.show_plan(robot_trajectory, self.robot_state(current))
        self.get_logger().warn('Saved reviewed plan revalidated. Commanding real motion ONLY after operator '
                               'types the exact confirmation phrase. No Servo is used.')
        self.execute(robot_trajectory, current, frozen_target)
        self.verify_stationary_target(frozen_target)


def main():
    parser = argparse.ArgumentParser(description='Real UR5 return to original saved pose: PLAN-ONLY by default')
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument('--execute', action='store_true', help='Supervised execution of a previously reviewed, saved exact trajectory')
    flags.add_argument('--verify-only', action='store_true', help='Read-only measurement against original target; NO motion')
    parser.add_argument('--file', default=str(DEFAULT_TARGET_FILE), help='Frozen original target JSON (NEVER modified)')
    parser.add_argument('--plan-file', default=str(DEFAULT_PLAN_FILE), help='Saved plan preview JSON; no overwrites')
    args = parser.parse_args()
    if os.environ.get('UR5_REAL_START_ACK') != 'YES':
        raise SystemExit('Set UR5_REAL_START_ACK=YES to acknowledge physical UR5 hardware.')
    rclpy.init()
    node = RealStart()
    fail = False
    try:
        node.run(args)
    except KeyboardInterrupt:
        node.get_logger().warn('User interrupted: requesting motion cancellation, if active.')
        fail = True
    except Exception as exc:
        node.get_logger().error(f'RETURN STOPPED: {type(exc).__name__}: {exc}')
        fail = True
    finally:
        node.request_cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if fail:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
