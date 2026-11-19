"""MOCK ONLY: Balanced RRT-Connect + Servo JointJog + TCP upper workspace enforcement.

Never use on real hardware. This is an unvalidated integration experiment;
subscribed Servo status is not a certified robot safety interlock.
"""
import argparse
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from control_msgs.msg import JointJog
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint,
                             PlanningScene, PlanningSceneComponents, RobotState, ServoStatus)
from moveit_msgs.srv import (ApplyPlanningScene, GetMotionPlan, GetPlanningScene,
                             GetPositionFK, GetStateValidity, ServoCommandType)
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64MultiArray
from .path import JointPath
from .optimization import SHORTCUT_ARCS, shortcut_path, smooth_path
from .optimization_policy import optimization_relative_reasons, optimization_proxy_floors
from .clearance import turning_score
from .search_policy import planning_modes, should_stop_search, MAX_SEARCH_ATTEMPTS, MAX_ABSOLUTE_PATH_LENGTH_RAD
from .workspace import UpperTCPWorkspace
from .clearance import (box_point_distance, score_clearance, pick_best,
                        normalized_sample_positions, path_diversity,
                        MIN_START_POINT_PROXY_M, MIN_EARLY_POINT_PROXY_M,
                        eligibility_reasons, balanced_cost, clearance_qualified_reference_length)

J = ('shoulder_pan_joint','shoulder_lift_joint','elbow_joint',
     'wrist_1_joint','wrist_2_joint','wrist_3_joint')
BENT = (0.0, -1.2, 1.1, -1.5, -1.2, 0.0)
# Offline joint snapshot previously verified on the real UR5, used here on MOCK only.
REAL_SNAPSHOT = (-1.5166, -0.5451, -0.8043, -0.1099, -1.3807, 1.2370)
OBSTACLE = 'rrt_servo_upper_obstacle'
OLD_DEMO_BOXES = ('rrt_servo_clearance_obstacle', 'rrt_servo_integrated_obstacle', 'hybrid_demo_obstacle', 'reactive_demo_box', 'auto_replan_demo_obstacle')
TARGET_OFFSETS = (
    (.80,-.15,.40,.05,.30,0),
    (-.80,-.15,.40,.05,-.30,0),
    (.60,.10,-.40,.15,.25,0),
    (-.60,.10,-.40,-.15,-.25,0),
    (.32,0,0,0,0,0), (-.32,0,0,0,0,0),
    (.20,.08,0,0,0,0), (-.20,-.08,0,0,0,0),
    (.20,0,.12,0,0,0), (-.20,0,-.12,0,0,0),
    (0,.12,0,0,0,0), (0,-.12,0,0,0,0),
)


class Integration(Node):
    def __init__(self, workspace, requested_start='auto', constrained_only=False, optimize_enabled=True):
        super().__init__('ur5_rrt_servo_relaxed')
        self.workspace = workspace
        self.workspace_constraints = workspace.make_constraints()
        self.requested_start = requested_start
        self.constrained_only = constrained_only
        self.optimize_enabled = bool(optimize_enabled)
        self.minimum_measured_tcp_z = math.inf
        self.workspace_checks = 0
        self.state = None
        self.joint_stamp = 0.0
        self.status = None
        self.status_stamp = 0.0
        self.status_text = ''
        self.status_events = []
        self.outputs = 0
        self.active = False
        self.pending_velocity = (0.0,)*6
        self.mock_joint_order = None
        self.brake_on_collision = False
        self.last_follow_metrics = None
        self.input_pub = self.create_publisher(JointJog,'/servo_node/delta_joint_cmds',10)
        self.scene_pub = self.create_publisher(PlanningScene,'/planning_scene',10)
        self.create_subscription(JointState,'/joint_states',self.on_joint,10)
        self.create_subscription(Float64MultiArray,'/forward_position_controller/commands',
                                 self.on_output,10)
        self.create_subscription(ServoStatus,'/servo_node/status',self.on_status,
            QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.mock_commands = self.create_publisher(Float64MultiArray,
            '/forward_position_controller/commands',10)
        self.hw = self.create_client(ListHardwareComponents,'/controller_manager/list_hardware_components')
        self.controllers = self.create_client(ListControllers,'/controller_manager/list_controllers')
        self.servo_switch = self.create_client(ServoCommandType,'/servo_node/switch_command_type')
        self.servo_params = self.create_client(GetParameters,'/servo_node/get_parameters')
        self.controller_params = self.create_client(GetParameters,
            '/forward_position_controller/get_parameters')
        self.keepalive_timer = self.create_timer(.035, self.keepalive)
        self.scene_srv = self.create_client(ApplyPlanningScene,'/apply_planning_scene')
        self.get_scene = self.create_client(GetPlanningScene,'/get_planning_scene')
        self.valid_srv = self.create_client(GetStateValidity,'/check_state_validity')
        self.fk_srv = self.create_client(GetPositionFK,'/compute_fk')
        self.plan_srv = self.create_client(GetMotionPlan,'/plan_kinematic_path')

    def on_joint(self,msg):
        if len(msg.position)==len(msg.name) and all(n in msg.name for n in J):
            self.state = {n: float(msg.position[msg.name.index(n)]) for n in J}
            self.joint_stamp = time.monotonic()

    def on_status(self,msg):
        code = int(msg.code)
        if code != self.status:
            self.get_logger().info(f'Servo: code={code} {msg.message}')
        self.status = code
        self.status_text = str(msg.message)
        self.status_stamp = time.monotonic()
        self.status_events.append((self.status_stamp,code))
        if len(self.status_events)>200:
            self.status_events=self.status_events[-200:]

    def on_output(self,_):
        self.outputs += 1

    def spin(self,sec):
        end=time.monotonic()+sec
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(self, timeout_sec=.020)

    def call(self,client,req,timeout=7.0):
        future=client.call_async(req)
        end=time.monotonic()+timeout
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(self, timeout_sec=.025)
            if future.done():
                if future.exception():
                    raise RuntimeError(f'{client.srv_name}: {future.exception()}')
                return future.result()
        raise RuntimeError(f'Service timeout: {client.srv_name}')

    def q(self):
        if self.state is None or time.monotonic()-self.joint_stamp>1.0:
            raise RuntimeError('Missing/stale joint feedback; refusing motion')
        return dict(self.state)

    @staticmethod
    def make_state(joints):
        msg=RobotState()
        msg.is_diff=True
        msg.joint_state.name=list(J)
        msg.joint_state.position=[float(joints[n]) for n in J]
        return msg

    def valid(self,joints):
        req=GetStateValidity.Request()
        req.group_name='ur_manipulator'
        req.robot_state=self.make_state(joints)
        req.constraints=self.workspace_constraints
        return bool(self.call(self.valid_srv,req).valid)

    def objects(self):
        req=GetPlanningScene.Request()
        req.components.components=PlanningSceneComponents.WORLD_OBJECT_NAMES
        result=self.call(self.get_scene,req)
        return {obj.id for obj in result.scene.world.collision_objects}

    def edit_object(self,name,center=None,size=.055):
        """MoveGroup authoritative scene via service; Servo diff via shared topic.

        Service first prevents the double-REMOVE race encountered previously.
        Publishing afterwards is required for Servo's separate scene monitor.
        """
        obj=CollisionObject()
        obj.id=name
        obj.header.frame_id='base_link'
        obj.operation=(CollisionObject.ADD if center is not None else CollisionObject.REMOVE)
        if center is not None:
            prim=SolidPrimitive()
            prim.type=SolidPrimitive.BOX
            prim.dimensions=[float(size)]*3
            obj.primitives=[prim]
            obj.pose.orientation.w=1.0
            pose=Pose()
            pose.position.x,pose.position.y,pose.position.z=map(float,center)
            pose.orientation.w=1.0
            obj.primitive_poses=[pose]
        diff=PlanningScene()
        diff.is_diff=True
        diff.robot_state.is_diff=True
        diff.world.collision_objects=[obj]
        present=name in self.objects()
        if center is not None or present:
            req=ApplyPlanningScene.Request()
            req.scene=diff
            result=self.call(self.scene_srv,req)
            expected=(center is not None)
            if (name in self.objects()) != expected:
                raise RuntimeError(f'MoveGroup scene update not confirmed: {name}, '
                                   f'service success={result.success}')
            if not result.success and expected:
                raise RuntimeError(f'MoveGroup rejected obstacle ADD: {name}')
        # Also remove stale objects from Servo, even if already absent in MoveGroup.
        deadline=time.monotonic()+3.0
        while self.scene_pub.get_subscription_count()<2 and time.monotonic()<deadline:
            self.spin(.06)
        if self.scene_pub.get_subscription_count()<2:
            raise RuntimeError('No scene sync: /planning_scene requires move_group and servo_node subscribers')
        self.scene_pub.publish(diff)
        self.spin(.20)
        if (name in self.objects()) != (center is not None):
            raise RuntimeError(f'Scene update did not persist for {name}')

    def reset_mock(self, target):
        req=GetParameters.Request()
        req.names=['joints']
        reply=self.call(self.controller_params,req)
        if not reply.values or len(reply.values[0].string_array_value)!=6:
            raise RuntimeError('Cannot establish forward position controller joint order')
        order=list(reply.values[0].string_array_value)
        self.mock_joint_order=order
        if set(order)!=set(J):
            raise RuntimeError(f'Unexpected mock controller joints: {order}')
        if not self.valid(target):
            raise RuntimeError('Chosen mock start pose is collision/workspace invalid; refusing reset')
        self.get_logger().info('MOCK ONLY: resetting simulated joints to chosen collision/workspace-checked start.')
        cmd=Float64MultiArray()
        cmd.data=[target[n] for n in order]
        for _ in range(12):
            self.mock_commands.publish(cmd)
            self.spin(.03)
        self.spin(.45)
        if max(abs(self.q()[n]-target[n]) for n in J)>.04:
            raise RuntimeError('Mock reset did not reach requested start position')

    def preflight(self,execute):
        clients=(self.hw,self.controllers,self.servo_switch,self.servo_params,
                 self.scene_srv,self.get_scene,self.valid_srv,self.fk_srv,self.plan_srv)
        for client in clients + ((self.controller_params,) if execute else ()):  # dry-run never resets joints
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f'Service not available: {client.srv_name}')
        hw=self.call(self.hw,ListHardwareComponents.Request()).component
        plugins=[getattr(h,'plugin_name','') for h in hw]
        if not plugins or any(p!='mock_components/GenericSystem' for p in plugins):
            raise RuntimeError(f'REFUSED: non-mock hardware discovered: {plugins}')
        active={c.name for c in self.call(self.controllers,ListControllers.Request()).controller
                if c.state=='active'}
        if 'forward_position_controller' not in active or active.intersection({
            'joint_trajectory_controller','scaled_joint_trajectory_controller',
            'forward_velocity_controller','passthrough_trajectory_controller'}):
            raise RuntimeError(f'Expected ONLY forward_position_controller for UR5 motion. '
                               f'Active controllers: {sorted(active)}')
        req=GetParameters.Request()
        names=['moveit_servo.check_collisions','moveit_servo.monitored_planning_scene_topic']
        req.names=names
        res=self.call(self.servo_params,req)
        if len(res.values)!=2 or res.values[0].type!=1 or not res.values[0].bool_value:
            raise RuntimeError('Servo collision checking is not confirmed ENABLED')
        if res.values[1].string_value!='/planning_scene':
            raise RuntimeError(f'Servo planning scene topic unexpected: {res.values[1].string_value}')
        request=ServoCommandType.Request()
        request.command_type=0   # Confirmed MoveIt JOINT_JOG enum; TWIST=1
        if not self.call(self.servo_switch,request).success:
            raise RuntimeError('MoveIt Servo refused JOINT_JOG mode')
        self.spin(.6)
        self.q()
        # Log the effective JointJog unit interpretation; do not modify Servo parameters.
        # UR's default is speed_units, in which the commanded values are rad/s.
        inspect=GetParameters.Request()
        inspect.names=['moveit_servo.command_in_type',
                       'moveit_servo.scale.joint',
                       'moveit_servo.publish_period',
                       'moveit_servo.override_velocity_scaling_factor']
        settings=self.call(self.servo_params,inspect).values
        unit=settings[0].string_value if settings[0].type==4 else '<unavailable>'
        if unit!='speed_units':
            raise RuntimeError('Expected MoveIt Servo speed_units JointJog configuration; '
                               f'found {unit!r}. Refusing to send mismatched speed commands.')
        details=[]
        for label, value in zip(inspect.names[1:],settings[1:]):
            details.append(f'{label.rsplit(".",1)[-1]}='
                           f'{value.double_value if value.type==3 else "unavailable"}')
        self.get_logger().info(f'SERVO CONFIG: command_in_type={unit}, '
                               + ', '.join(details) + '; input cap=0.11 rad/s')
        self.get_logger().info('UPPER WORKSPACE ENABLED: '+self.workspace.fmt())
        self.get_logger().info('PRECHECK PASS: MOCK hardware, Servo collision checking, '
                               'joint-jog command mode, forward position controller, MoveIt services')

    def plan(self,start,goal,timeout=9.0, prefer_joint_only=False):
        """Prefer joint-space sampling; enforce upper TCP workspace on *every*
        accepted path through independent state-validity/FK sampling.

        The position path constraint can produce very long OMPL solutions in this
        broad TCP box. On MOCK only, first try an ordinary joint-space RRTConnect
        plan and reject it unless the full sampled trajectory satisfies the
        same workspace constraint and modeled collision scene. If that fails,
        fall back to the original constrained OMPL request. Never accept a plan
        merely because OMPL reported SUCCESS.
        """
        strategies = planning_modes(self.constrained_only, prefer_joint_only)
        for strategy in strategies:
            req=GetMotionPlan.Request()
            r=req.motion_plan_request
            r.group_name='ur_manipulator'
            r.pipeline_id='ompl'
            r.planner_id=''  # configured RRTConnect
            r.allowed_planning_time=6.0
            r.num_planning_attempts=1
            r.max_velocity_scaling_factor=.06
            r.max_acceleration_scaling_factor=.06
            r.start_state=self.make_state(start)
            # Do not confuse OMPL's TCP-constrained search with enforcement:
            # both modes MUST pass the independent MoveIt constraint and FK
            # trajectory verification below.
            r.path_constraints=(self.workspace_constraints if
                                strategy=='TCP-constrained' else Constraints())
            cons=Constraints()
            for n in J:
                c=JointConstraint()
                c.joint_name=n
                c.position=float(goal[n])
                c.tolerance_above=.02
                c.tolerance_below=.02
                c.weight=1.0
                cons.joint_constraints.append(c)
            r.goal_constraints=[cons]
            result=self.call(self.plan_srv,req,timeout).motion_plan_response
            traj=result.trajectory.joint_trajectory
            if (result.error_code.val!=1 or len(traj.points)<2
                    or set(traj.joint_names)!=set(J)):
                self.get_logger().warn(f'PLANNER [{strategy}]: no valid trajectory response')
                continue
            try:
                path=JointPath([p.positions for p in traj.points],list(traj.joint_names),J)
                self.verify_path_workspace(path,f'PLANNER [{strategy}]')
            except (RuntimeError, ValueError) as exc:
                self.get_logger().warn(f'PLANNER [{strategy}] REJECTED: {exc}')
                continue
            self.get_logger().info(
                f'PLANNER [{strategy}] ACCEPTED: length={path.length:.3f} joint-rad, '
                f'waypoints={len(traj.points)}; all sampled workspace + MoveIt '
                'collision checks passed')
            return traj
        return None

    def choose_start(self):
        """Choose start from verified MOCK candidate poses, fail closed if neither fits."""
        configurations={
            'bent-sim':dict(zip(J,BENT)),
            'real-snapshot':dict(zip(J,REAL_SNAPSHOT)),
        }
        names=(('bent-sim','real-snapshot') if self.requested_start=='auto'
               else (self.requested_start,))
        for name in names:
            q=configurations[name]
            if not self.valid(q):
                self.get_logger().warn(f'MOCK start {name} violates collision or upper-workspace constraint')
                continue
            xyz=self.fk(q,'tool0')
            if xyz is None or not self.workspace.contains(xyz, margin=0.015):
                self.get_logger().warn(f'MOCK start {name} is outside interior of {self.workspace.fmt()}')
                continue
            self.get_logger().info(f'UPPER START SELECTED: {name}; tool0 in base_link='
                                   f'({xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f})m')
            return q
        raise RuntimeError('No mock start satisfies upper TCP workspace and MoveIt collision model; '
                           'no motion. Try --start real-snapshot or review --min-z.')

    def verify_path_workspace(self,path,label,samples=None):
        """Sample whole joint path against both geometry and tool0 xyz limits.

        Checks finite samples, not the continuously swept volume. The workspace
        constraint also applies in MoveIt planning and state validation.
        """
        count=(max(101,min(351,math.ceil(path.length/0.012)+1))
               if samples is None else samples)
        minz=math.inf
        for f in normalized_sample_positions(count,start=0.0):
            q=dict(zip(J,path.at(path.length*f)))
            if not self.valid(q):
                raise RuntimeError(f'{label}: collision or workspace state invalid at {f:.1%}')
            xyz=self.fk(q,'tool0')
            if xyz is None or not self.workspace.contains(xyz):
                raise RuntimeError(f'{label}: FK tool0 outside {self.workspace.fmt()} at {f:.1%}: {xyz}')
            minz=min(minz,xyz[2])
        self.get_logger().info(f'UPPER PATH PASS: {label}, {count} samples, '
                               f'min TCP z={minz:.3f}m >= {self.workspace.min_z:.3f}m')
        return minz

    def guard_servo_workspace(self,joints,velocities,lookahead_s=0.20):
        """Conservative mock Servo guard: current and short predicted TCP xyz."""
        q=dict(joints)
        cur=self.fk(q,'tool0')
        self.workspace_checks+=1
        if cur is None or not self.workspace.contains(cur,margin=0.0):
            raise RuntimeError(f'WORKSPACE STOP: measured TCP outside allowed box: {cur}')
        self.minimum_measured_tcp_z=min(self.minimum_measured_tcp_z,cur[2])
        pred={n:q[n]+float(velocities[i])*lookahead_s for i,n in enumerate(J)}
        future=self.fk(pred,'tool0')
        if future is None or not self.workspace.contains(future,margin=0.010):
            raise RuntimeError(f'WORKSPACE STOP: projected tool0 violates 1cm inner guard: '
                               f'{future}; current={cur}. No further motion requested.')

    def select_goal(self,initial):
        for changes in TARGET_OFFSETS:
            goal={n:initial[n]+changes[i] for i,n in enumerate(J)}
            if any(abs(v)>4.5 for v in goal.values()) or not self.valid(goal):
                continue
            traj=self.plan(initial,goal)
            if traj:
                path=JointPath([p.positions for p in traj.points],list(traj.joint_names),J)
                self.get_logger().info('RRTConnect initial plan found: '
                                       f'{len(traj.points)} waypoints, length={path.length:.2f} joint-rad')
                return goal,traj,path
        raise RuntimeError('No reachable upper-workspace-constrained RRTConnect goal from mock start')

    def fk(self,joints,link):
        req=GetPositionFK.Request()
        req.header.frame_id='base_link'
        req.header.stamp=self.get_clock().now().to_msg()
        req.fk_link_names=[link]
        req.robot_state=self.make_state(joints)
        answer=self.call(self.fk_srv,req)
        if answer.error_code.val!=1 or len(answer.pose_stamped)!=1:
            return None
        p=answer.pose_stamped[0].pose.position
        return (p.x,p.y,p.z)

    def fk_point_proxy(self, joints, center, size):
        """Distance from selected FK joint origins, not full robot geometry.

        This is only an offline RANKING proxy; all collision validity tests
        still use actual MoveIt robot geometry against the ORIGINAL box.
        """
        req=GetPositionFK.Request()
        req.header.frame_id='base_link'
        req.header.stamp=self.get_clock().now().to_msg()
        req.fk_link_names=['wrist_3_link','wrist_2_link','forearm_link']
        req.robot_state=self.make_state(joints)
        res=self.call(self.fk_srv,req)
        if (res.error_code.val != 1
                or len(res.pose_stamped) != len(req.fk_link_names)
                or set(res.fk_link_names) != set(req.fk_link_names)):
            raise RuntimeError(
                'FK clearance proxy unavailable: '
                f'MoveIt error_code={res.error_code.val}, '
                f'requested_links={list(req.fk_link_names)}, '
                f'returned_links={list(res.fk_link_names)}, '
                f'returned_poses={len(res.pose_stamped)}; refusing ranking')
        return min(box_point_distance((p.pose.position.x,p.pose.position.y,p.pose.position.z),
                                      center,size) for p in res.pose_stamped)

    def require_early_clearance(self, joints, center, size):
        if not self.valid(joints):
            raise RuntimeError('Stopped state invalid in MoveIt; refusing motion')
        d=self.fk_point_proxy(joints,center,size)
        self.get_logger().info(f'STOPPED POSE CHECK: minimum FK-origin point distance '
                               f'{100*d:.1f}cm (heuristic, not robot-body clearance)')
        if d<MIN_START_POINT_PROXY_M:
            raise RuntimeError('Stopped too close to new obstacle for this mock experiment; '
                               'refusing automatic recovery')
        if self.status in (4,5):
            raise RuntimeError(f'Servo collision warning/halt while stopped '
                               f'(code={self.status}); refusing automatic recovery')

    def find_barrier(self,start,goal,path):
        self.get_logger().info('Searching a replannable obstacle along the planned path...')
        for frac in (.35,.50,.60,.67,.75,.77,.87):
            mid=dict(zip(J,path.at(frac*path.length)))
            for link in ('wrist_3_link','wrist_2_link','forearm_link'):
                center=self.fk(mid,link)
                if center is None:
                    continue
                for size in (.055,.075,.095):
                    self.edit_object(OBSTACLE,center,size)
                    try:
                        if not self.valid(start) or not self.valid(goal) or self.valid(mid):
                            continue
                        # Favor virtual obstacles that are discoverable before
                        # the mock arm reaches them (FK-point ranking proxy).
                        p05=dict(zip(J,path.at(.05*path.length)))
                        if (self.fk_point_proxy(start,center,size)<.060 or
                                self.fk_point_proxy(p05,center,size)<.050):
                            continue
                        alternative=self.plan(start,goal)
                        if alternative is None:
                            continue
                        self.get_logger().info(
                            f'SCENE PREFLIGHT PASS: {size*100:.1f}cm {link} box at '
                            f'{frac*100:.0f}% path, start/goal valid, initial route blocked, '
                            'alternative route found.')
                        return center,size,frac
                    finally:
                        self.edit_object(OBSTACLE)
        raise RuntimeError('No geometry-verified replannable virtual obstacle found')

    def jog(self,velocities):
        msg=JointJog()
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id='base_link'
        msg.joint_names=list(J)
        msg.velocities=[float(x) for x in velocities]
        self.input_pub.publish(msg)

    def keepalive(self):
        """Continue joint-jog input while planning-scene service calls run.

        If a collision code is observed during the first path, send zeros
        immediately; this timer executes during our spin-based service waits.
        """
        if self.active:
            if self.brake_on_collision and self.status in (4,5):
                self.jog((0.0,)*6)
            else:
                self.jog(self.pending_velocity)

    def halt(self):
        self.active=False
        self.pending_velocity=(0.0,)*6
        for _ in range(35):
            if not rclpy.ok():
                break
            self.jog((0.0,)*6)
            self.spin(.025)
        self.active=False

    def wait_stopped(self):
        stable=0
        for _ in range(15):
            a=self.q()
            self.spin(.20)
            b=self.q()
            stable=(stable+1) if max(abs(a[n]-b[n]) for n in J)<.002 else 0
            if stable>=3:
                return
        raise RuntimeError('Mock joint state did not remain stable after zero jog; no replan')

    def mock_joint_state_wakeup(self):
        """Make a *small*, collision-checked position change on MOCK hardware.

        In some MoveIt2 versions CurrentStateMonitor waits for a changing
        joint position; repeated identical mock position updates alone do not
        unblock Servo. This may only be used after the hardware/controller
        guards in preflight and before active Servo motion.
        """
        if self.active or self.mock_joint_order is None:
            raise RuntimeError('Mock wake-up refused: invalid control state')
        if OBSTACLE in self.objects():
            raise RuntimeError('Mock wake-up refused: obstacle still installed')
        original=self.q()
        if not self.valid(original):
            raise RuntimeError('Mock wake-up refused: current joints invalid')
        nudged=None
        for joint in ('shoulder_pan_joint','wrist_3_joint','elbow_joint'):
            for increment in (.012,-.012):
                trial=dict(original)
                trial[joint]+=increment
                if self.valid(trial):
                    nudged=trial
                    break
            if nudged is not None:
                break
        if nudged is None:
            raise RuntimeError('No collision-free 0.012-rad mock wake-up pose')
        self.get_logger().warn(
            'Servo has not initialized: applying a 0.012-rad collision-checked '
            'MOCK-ONLY joint-state wake-up, then returning to start.')
        for destination in (nudged, original):
            command=Float64MultiArray()
            command.data=[destination[n] for n in self.mock_joint_order]
            for _ in range(8):
                self.mock_commands.publish(command)
                self.spin(.035)
            self.spin(.12)
            if max(abs(self.q()[n]-destination[n]) for n in J)>.005:
                raise RuntimeError('Mock wake-up command did not reach expected joint positions')
        self.spin(.30)

    def prime_servo(self):
        """Require fresh collision-safe Servo status and actual output.

        Some ROS mock hardware + MoveIt CurrentStateMonitor configurations
        do not initialize on repeated identical joint positions. We perform
        exactly one geometry-checked tiny mock-state wake-up if necessary.
        """
        if self.input_pub.get_subscription_count()<1:
            raise RuntimeError('Servo JOINT_JOG input has no subscribers')
        started=time.monotonic()
        initial_outputs=self.outputs
        did_wakeup=False
        while time.monotonic()-started<9.0:
            self.jog((0.0,)*6)
            self.spin(.04)
            if (self.status_stamp>started and self.status==0
                    and self.outputs-initial_outputs>=5):
                self.get_logger().info(
                    f'SERVO READY: fresh status=0 and '
                    f'{self.outputs-initial_outputs} new controller outputs.')
                return
            if self.status_stamp>started and self.status in (2,5,6):
                raise RuntimeError(f'Servo halted during startup, status={self.status}')
            if not did_wakeup and time.monotonic()-started>=2.0:
                did_wakeup=True
                self.mock_joint_state_wakeup()
                self.get_logger().info('MOCK state wake-up finished; retrying Servo readiness.')
        raise RuntimeError(
            f'Servo readiness not established after mock wake-up '
            f'(status={self.status}, new outputs={self.outputs-initial_outputs}, '
            f'joint-jog subscribers={self.input_pub.get_subscription_count()}). '
            'See Servo launch terminal for Waiting to receive robot state update.')

    def follow(self,path,stop_on_servo_collision,inject=None,timeout=110.0):
        """Servo executes RRT path via JOINT_JOG; no trajectory controller active.

        inject: add the virtual obstacle AFTER a verified early stop.
        Returns 'blocked' or 'goal'. Simulated perception triggers the stop.
        """
        start=time.monotonic()
        last_progress=start
        last_progress_arc=0.0
        max_arc=0.0
        obstacle_stamp=None
        last_state_check=0.0
        last_workspace_check=0.0
        init=self.q()
        start_outputs=self.outputs
        loop_count=0
        log_time=start
        log_arc=0.0
        log_joint_positions=tuple(init[n] for n in J)
        last_status_tick=start
        collision_slow_seconds=0.0
        no_warning_seconds=0.0
        self.get_logger().info(
            f'FOLLOW START: RRTConnect path length={path.length:.3f} joint-rad, '
            f'maximum runtime={timeout:.0f}s, commanded cap=0.11 rad/s '
            '(actual motion may be slower).')
        self.brake_on_collision=True  # send zero immediately on Servo status 4/5
        self.pending_velocity=(0.0,)*6
        self.active=True
        while rclpy.ok() and time.monotonic()-start<timeout:
            now=time.monotonic()
            dt=max(0.0,now-last_status_tick)
            if self.status==4:
                collision_slow_seconds+=dt
            elif self.status==0:
                no_warning_seconds+=dt
            last_status_tick=now
            q=self.q()
            arr=tuple(q[n] for n in J)
            arc=path.closest(arr,max(0.0,last_progress_arc-.04))
            arc=max(last_progress_arc,arc)
            last_progress_arc=arc
            if arc>max_arc+.003:
                max_arc=arc
                last_progress=now
            if now-last_progress>9.0:
                raise RuntimeError('NO_PROGRESS: Servo did not advance along planned path')
            # Ensure feedback is still collision-free, independently of Servo status.
            if now-last_state_check>.30:
                last_state_check=now
                if not self.valid(q):
                    raise RuntimeError('CURRENT STATE INVALID (collision or TCP workspace): stopping')
            # On simulated perception, STOP FIRST; never place a newly seen
            # obstacle "inside" a still-moving robot in the live scene.
            if inject is not None and obstacle_stamp is None and arc/path.length>=.016:
                moved=max(abs(q[n]-init[n]) for n in J)
                if moved<.003 or arc/path.length>.15:
                    raise RuntimeError('Unexpected mock perception timing or movement')
                self.get_logger().info(
                    f'EARLY VIRTUAL PERCEPTION EVENT at {100*arc/path.length:.1f}% path: '
                    'zero jog + verified stop BEFORE obstacle insertion.')
                self.halt()
                self.wait_stopped()
                obstacle_stamp=time.monotonic()
                self.pending_velocity=(0.0,)*6
                self.brake_on_collision=True
                self.active=True    # keep sending zero jog while ROS services spin
                inject()
                self.spin(.35)
                if not self.valid(self.q()):
                    raise RuntimeError('New box collides with stopped robot; no recovery')
                # Watchdog tests the *remaining* original path in unchanged
                # new obstacle geometry and confirms a future invalid pose.
                stopped_q=self.q()
                s=path.closest(tuple(stopped_q[n] for n in J))
                blocked=False
                for f in normalized_sample_positions(65,start=0.0):
                    a=s+(path.length-s)*f
                    if not self.valid(dict(zip(J,path.at(a)))):
                        self.get_logger().info(
                            f'PATH WATCHDOG: future collision predicted at '
                            f'{100*a/path.length:.1f}% of original path.')
                        blocked=True
                        break
                if not blocked:
                    raise RuntimeError('No future path blockage confirmed; refusing unnecessary replan')
                if self.status in (4,5):
                    raise RuntimeError(f'Obstacle appeared too close: Servo code {self.status}; '
                                       'automatic escape prohibited')
                self.last_follow_metrics={
                    'kind':'initial','elapsed_s':time.monotonic()-start,
                    'status4_s':collision_slow_seconds,
                    'status0_s':no_warning_seconds,'length_rad':path.length}
                return 'blocked'
            if self.status in (2,5,6):
                raise RuntimeError(f'Servo stop/status {self.status}; refusing motion')
            if stop_on_servo_collision and self.status==4:
                raise RuntimeError('Servo collision deceleration before early perception stop')
            if not stop_on_servo_collision and self.status==4:
                self.halt()
                raise RuntimeError('REPLAN SAFETY STOP: Servo status 4; '
                                   'no creeping toward obstacle allowed')
            if path.max_goal_error(arr)<.04 and arc/path.length>.90:
                self.halt()
                self.wait_stopped()
                self.last_follow_metrics={
                    'kind':'replanned', 'elapsed_s':time.monotonic()-start,
                    'status4_s':collision_slow_seconds,
                    'status0_s':no_warning_seconds,
                    'length_rad':path.length}
                return 'goal'
            proposal=tuple(path.command(arr,arc))
            # Halt the incoming stream while FK services check the current and
            # a short-lookahead joint state, then publish only if valid.
            # This is a simulated soft guard, NOT a real-time safety interlock.
            if now-last_workspace_check>=0.15:
                self.pending_velocity=(0.0,)*6
                self.guard_servo_workspace(q,proposal)
                last_workspace_check=time.monotonic()
            self.pending_velocity=proposal
            self.jog(self.pending_velocity)
            self.spin(.033) # ~30 Hz JointJog input; Servo handles smoothing
            loop_count+=1
            if loop_count==30 and self.outputs-start_outputs<5:
                raise RuntimeError('Servo not publishing positions to forward controller')
            if loop_count%150==0:
                elapsed=max(.001,time.monotonic()-log_time)
                rate=(arc-log_arc)/elapsed
                measured=max(abs(a-b) for a,b in zip(arr,log_joint_positions))/elapsed
                requested=max(abs(v) for v in self.pending_velocity)
                self.get_logger().info(
                    f'Servo following path: {100*arc/path.length:.1f}% progress, '
                    f'path_rate={rate:.4f} joint-rad/s, '
                    f'max_joint_feedback_rate={measured:.4f} rad/s, '
                    f'jog_requested={requested:.3f} rad/s, '
                    f'status={self.status}, output messages={self.outputs-start_outputs}, '
                    f'elapsed={time.monotonic()-start:.0f}/{timeout:.0f}s')
                log_time=time.monotonic()
                log_arc=arc
                log_joint_positions=arr
        raise RuntimeError('Servo path following TIMEOUT; no false success')

    def verify_obstacle_geometry(self, expected_size):
        """Read back original obstacle dimensions from MoveGroup's scene."""
        req=GetPlanningScene.Request()
        req.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        answer=self.call(self.get_scene,req)
        match=[o for o in answer.scene.world.collision_objects if o.id==OBSTACLE]
        if len(match)!=1 or len(match[0].primitives)!=1:
            raise RuntimeError('Clearance box geometry not found in MoveGroup scene')
        dims=match[0].primitives[0].dimensions
        if len(dims)!=3 or max(abs(float(x)-expected_size) for x in dims)>1.e-4:
            raise RuntimeError(f'Clearance box dimensions mismatch: got {list(dims)}, '
                               f'expected {[expected_size]*3}')

    def optimize_safe_path(self, selected, baseline_result, center, size, shortest_ref):
        """Try short joint-space shortcuts and one smoothing step, fail closed.

        Every accepted modification has independent whole-path MoveIt collision
        + TCP-workspace sampling and passes ALL original escape/clearance gates.
        Keep original route if optimizations fail; NEVER alter live obstacle.
        """
        if not self.optimize_enabled:
            self.get_logger().info('OPTIMIZATION DISABLED (comparison baseline).')
            return selected,baseline_result
        self.verify_obstacle_geometry(size)
        original=selected
        best_path, best_score = selected,baseline_result
        accepted=0
        trial_count=0
        floor_whole, floor_early = optimization_proxy_floors(baseline_result)
        self.get_logger().info(
            f'PATH OPTIMIZATION START: original={original.length:.3f}rad, '
            f'turning_proxy={turning_score(original):.3f}; '
            '8 bounded chord attempts + one corner-smoothing attempt; '
            f'v1.8 bounded FK-point proxy floors: whole={100*floor_whole:.1f}cm, '
            f'early={100*floor_early:.1f}cm; '
            'original MoveIt collision, absolute clearance/escape and TCP gates unchanged. '
            'FK point proxies are NOT robot-body clearance.')

        def consider(proposal,label,allow_turn_gain=False):
            nonlocal best_path,best_score,accepted,trial_count
            trial_count+=1
            # Reject non-improvements before expensive service checks.
            if (proposal.length >= best_path.length-.015 and not allow_turn_gain):
                return
            if proposal.length > best_path.length + 1e-6:
                return
            # Full sampled MoveIt collision validity and FK TCP workspace checks
            # against the ORIGINAL (unchanged) obstacle, not inflated geometry.
            try:
                samples=max(151,min(401,math.ceil(proposal.length/.012)+1))
                self.verify_path_workspace(proposal,'OPTIMIZER '+label,samples=samples)
                distances=[self.fk_point_proxy(
                    dict(zip(J,proposal.at(proposal.length*f))),center,size)
                    for f in normalized_sample_positions(41,start=0.0)]
                score=score_clearance(proposal,distances)
                reasons=eligibility_reasons(score,shortest_ref)
                # Retain all ORIGINAL hard eligibility requirements. Relax only
                # the v1.7 *additional* near-baseline comparisons. Require the
                # optimized route to retain >=65% of baseline FK-origin proxy
                # (and >=7 cm), while preserving absolute early-escape/dip gates.
                # We do not compare relative first-20% gains because shortening
                # changes how much absolute arc that fraction represents.
                reasons.extend(optimization_relative_reasons(baseline_result, score))
                if reasons:
                    self.get_logger().info(
                        f'OPTIMIZER REJECT {label}: {"; ".join(reasons)}; '
                        f'candidate={proposal.length:.3f}rad')
                    return
                old_turn=turning_score(best_path)
                new_turn=turning_score(proposal)
                short_gain=best_path.length-proposal.length
                if short_gain < .015 and (not allow_turn_gain or new_turn>old_turn-.02):
                    return
                if self.status in (4,5):
                    raise RuntimeError('Servo collision warning while optimizing; refusing recovery')
                self.get_logger().info(
                    f'OPTIMIZER ACCEPT {label}: {best_path.length:.3f}rad -> '
                    f'{proposal.length:.3f}rad; turning {old_turn:.3f}->{new_turn:.3f}; '
                    f'min FK-point proxy {100*score.min_point_proxy_m:.1f}cm')
                best_path,best_score=proposal,score
                accepted+=1
            except (RuntimeError,ValueError) as exc:
                self.get_logger().info(f'OPTIMIZER REJECT {label}: {exc}')

        for i,(a,b) in enumerate(SHORTCUT_ARCS,1):
            if self.status in (4,5):
                raise RuntimeError('Servo collision warning before optimizer trial')
            try:
                proposed=shortcut_path(best_path,a,b)
            except ValueError:
                continue
            consider(proposed,f'shortcut#{i} [{a:.0%},{b:.0%}]')
        try:
            proposal=smooth_path(best_path)
            consider(proposal,'joint-corner smoothing',allow_turn_gain=True)
        except ValueError as exc:
            self.get_logger().info(f'OPTIMIZER SMOOTHING SKIPPED: {exc}')

        self.verify_obstacle_geometry(size)
        # Re-verify FINAL route to avoid returning a partially checked result.
        self.verify_path_workspace(best_path,'OPTIMIZER FINAL ROUTE',
            samples=max(151,min(401,math.ceil(best_path.length/.012)+1)))
        if eligibility_reasons(best_score,shortest_ref) or optimization_relative_reasons(baseline_result, best_score):
            raise RuntimeError('Optimized result failed original or bounded proxy gates; no motion')
        if self.status in (4,5):
            raise RuntimeError('Servo collision warning after optimization; no recovery')
        reduction=100*(1-best_path.length/original.length)
        self.get_logger().info(
            f'PATH OPTIMIZATION SUMMARY: before={original.length:.3f}rad, '
            f'after={best_path.length:.3f}rad, reduction={reduction:.1f}%, '
            f'accepted={accepted}/{trial_count}; '
            f'original box unchanged; MOCK ONLY. '
            'No continuous-motion or physical-clearance guarantee.')
        return best_path,best_score

    def clearance_replan(self, start, goal, center, original_size, hold_zero=True):
        """Score 100% of each planned path WITHOUT inflating live scene objects.

        Actual geometry is checked by MoveIt /check_state_validity at 101
        discrete path samples. Offline FK link-origin distances are only
        used for path ranking; they do NOT certify physical clearance.
        """
        if not self.valid(start) or not self.valid(goal):
            raise RuntimeError('Start/goal invalid before clearance search')
        self.verify_obstacle_geometry(original_size)
        self.active=bool(hold_zero)
        self.pending_velocity=(0.0,)*6
        self.brake_on_collision=True
        candidates=[]
        results=[]
        try:
            # OMPL is stochastic. Four arbitrary distinct samples are not enough:
            # prefer joint-space alternatives and keep searching until there are
            # 2 viable escape-first routes or the bounded trial budget is used.
            # A rare TCP-constrained fallback remains available, but expensive
            # long detours are never eligible merely because they are valid.
            self.get_logger().info(
                f'CLEARANCE SEARCH: up to {MAX_SEARCH_ATTEMPTS} planning attempts, '
                'stop after 2 eligible distinct paths (at least 6 attempts). '
                'Path-length reference excludes clearance-rejected routes. ''Original obstacle and all collision/escape thresholds unchanged.')
            for attempt in range(MAX_SEARCH_ATTEMPTS):
                # Prefer joint-space OMPL on most attempts. Every returned path
                # is separately validated with the SAME TCP workspace constraint.
                joint_only = (attempt % 6 != 5)
                traj=self.plan(start,goal,timeout=9.0,
                               prefer_joint_only=joint_only)
                if traj is None:
                    self.get_logger().warn(f'Candidate attempt {attempt+1}: no acceptable RRTConnect route')
                    continue
                path=JointPath([p.positions for p in traj.points],list(traj.joint_names),J)
                # Reject guaranteed-overlimit detours early. This is an existing
                # guard, not a tightened threshold. Never force acceptance.
                if path.length > MAX_ABSOLUTE_PATH_LENGTH_RAD:
                    self.get_logger().info(
                        f'Candidate attempt {attempt+1}: {path.length:.3f}rad '
                        f'exceeds existing {MAX_ABSOLUTE_PATH_LENGTH_RAD:.1f}rad cap; '
                        'skip instead of using it as one of four candidates.')
                    continue
                if any(not self.valid(dict(zip(J,path.at(path.length*f))))
                       for f in normalized_sample_positions(101,start=0.0)):
                    self.get_logger().warn(f'Candidate attempt {attempt+1}: invalid in original scene')
                    continue
                try:
                    self.verify_path_workspace(path,'replan candidate',samples=101)
                except RuntimeError as exc:
                    self.get_logger().warn(f'Candidate attempt {attempt+1} rejected: {exc}')
                    continue
                if any(not path_diversity(path,old) for old in candidates):
                    continue
                candidates.append(path)
                distances=[]
                for f in normalized_sample_positions(41,start=0.0):
                    q=dict(zip(J,path.at(path.length*f)))
                    distances.append(self.fk_point_proxy(q,center,original_size))
                result=score_clearance(path,distances)
                results.append(result)
                self.get_logger().info(
                    f'CLEARANCE CANDIDATE {len(results)} (attempt {attempt+1}): '
                    f'{result.describe()}; length={path.length:.3f}rad; '
                    '101/101 sampled MoveIt states valid')
                # Relative length cap is measured against the shortest candidate
                # that passes absolute clearance and early-escape checks.
                shortest=clearance_qualified_reference_length(results)
                reasons=eligibility_reasons(result, shortest)
                if reasons:
                    self.get_logger().warn(
                        f'CLEARANCE REJECT candidate {len(results)}: '
                        f'{"; ".join(reasons)}')
                else:
                    self.get_logger().info(
                        f'CLEARANCE ELIGIBLE candidate {len(results)} '
                        f'({path.length:.3f}rad)')
                eligible_count=sum(not eligibility_reasons(r,shortest)
                                   for r in results)
                if should_stop_search(attempt+1, eligible_count):
                    self.get_logger().info(
                        f'CLEARANCE SEARCH FINISHED after {attempt+1} attempts; '
                        f'{len(results)} distinct paths, '
                        f'{eligible_count} currently eligible')
                    break
            if not results:
                raise RuntimeError('No short, collision-checked RRTConnect route '
                                   'in original scene after bounded search')
            shortest_generated=min(r.path.length for r in results)
            shortest=clearance_qualified_reference_length(results)
            eligible_count=sum(not eligibility_reasons(r,shortest) for r in results)
            self.get_logger().info(
                f'CLEARANCE SEARCH SUMMARY: {len(results)} distinct short paths, '
                f'{eligible_count} pass unchanged safety heuristics; '
                f'shortest-generated={shortest_generated:.3f}rad, '
                f'shortest-clearance-qualified={shortest:.3f}rad; '
                'length ratio uses only clearance-qualified paths')
            for i,r in enumerate(results,1):
                issues=eligibility_reasons(r,shortest)
                if issues:
                    self.get_logger().warn(
                        f'CLEARANCE REJECT candidate {i}: {"; ".join(issues)}; '
                        f'length={r.path.length:.3f}rad; {r.describe()}')
                else:
                    self.get_logger().info(
                        f'CLEARANCE ELIGIBLE candidate {i}: '
                        f'length={r.path.length:.3f}rad; {r.describe()}')
            path,result=pick_best(results)
            eligible=[r for r in results if not eligibility_reasons(r,shortest)]
            shortest_eligible=min(r.path.length for r in eligible)
            for i,r in enumerate(results,1):
                if r in eligible:
                    cost,len_ratio,proxy_penalty,turn_penalty=balanced_cost(r,shortest_eligible)
                    self.get_logger().info(
                        f'BALANCED CANDIDATE {i}: cost={cost:.3f}, '
                        f'joint-length={r.path.length:.3f}rad, '
                        f'length-ratio={len_ratio:.2f}, '
                        f'clearance-soft-penalty={proxy_penalty:.2f}, '
                        f'joint-turning-penalty={turn_penalty:.2f}; eligible')
            final_cost,_,_,_=balanced_cost(result,shortest_eligible)
            self.verify_obstacle_geometry(original_size)
            if not self.valid(start):
                raise RuntimeError('Start invalid after balanced ranking')
            self.get_logger().info('BALANCED RANKING (WHOLE PATH, GATES UNCHANGED): '
                                   f'{len(results)} evaluated, '
                                   f'{len(eligible)} eligible, '
                                   f'selected length={path.length:.3f}rad, '
                                   f'detour={path.length/shortest:.2f}x clearance-qualified shortest, '
                                   f'balanced-cost={final_cost:.3f}; '
                                   f'{result.describe()}. '
                                   'Ranking uses length + soft FK clearance + joint turning ONLY '
                                   'after clearance/early-escape, MoveIt collision, and TCP constraints. '
                                   'Original obstacle unchanged. FK point distances are not robot-body clearance.')
            path,result=self.optimize_safe_path(path,result,center,original_size,shortest)
            return path,result
        finally:
            self.pending_velocity=(0.0,)*6
            self.active=False
            self.brake_on_collision=False

    def run(self,execute):
        self.preflight(execute)
        # Clear only obstacles from the previous experimental packages.
        for obj in (OBSTACLE,)+OLD_DEMO_BOXES:
            if obj in self.objects():
                self.edit_object(obj)
                self.get_logger().info(f'Cleared old virtual demo obstacle: {obj}')
        self.spin(.30)
        planned_start=self.choose_start()
        if execute:
            self.reset_mock(planned_start)
            start=self.q()  # Read measured mock state, not an assumed joint array.
        else:
            start=planned_start
            self.get_logger().info(
                'DRY RUN: planned start matches --execute-mock; mock joints unchanged.')
        if not self.valid(start):
            raise RuntimeError('Chosen simulation start joints invalid in planning scene')
        goal,initial,path=self.select_goal(start)
        center,size,fraction=self.find_barrier(start,goal,path)
        if not execute:
            self.edit_object(OBSTACLE,center,size)
            try:
                candidate,summary=self.clearance_replan(start,goal,center,size,hold_zero=False)
                self.get_logger().info(
                    f'DRY RUN PASS: balanced full-path ranking selected route '
                    f'{candidate.length:.3f} joint-rad; FK-proxy diagnostic={summary.score_m:.3f}m; '
                    'NO robot motion requested.')
            finally:
                self.edit_object(OBSTACLE)
            return
        # let the final obstacle removal reach both planning scene monitors.
        self.spin(.8)
        self.prime_servo()
        self.get_logger().info('EXECUTION ENABLED: RRTConnect path via Servo JOINT_JOG (MOCK ONLY).')
        result=self.follow(path,stop_on_servo_collision=True,
                           inject=lambda:self.edit_object(OBSTACLE,center,size),timeout=120.0)
        if result!='blocked':
            raise RuntimeError('No confirmed future-path obstacle event')
        self.get_logger().info('PROACTIVE STOP + BLOCKED ORIGINAL PATH CONFIRMED: '
                               'replanning from measured stopped joints.')
        stopped=self.q()
        self.require_early_clearance(stopped,center,size)
        alt,summary=self.clearance_replan(stopped,goal,center,size)
        self.get_logger().info(
            f'CLEARANCE REPLAN SELECTED: path length={alt.length:.3f} joint-rad, '
            f'FK-proxy-diagnostic={summary.score_m:.3f}m, {summary.describe()}. '
            'Original obstacle only; no inflation in Servo scene.')
        self.spin(.65)
        if not self.valid(self.q()):
            raise RuntimeError('Stop state invalid after clearance ranking')
        if not self.valid(goal):
            raise RuntimeError('Goal invalid after ranking')
        self.require_early_clearance(self.q(),center,size)
        self.get_logger().info('LIVE SCENE CHECK PASS: obstacle size unchanged')
        # Retain a bounded maximum duration and the independent 9s
        # no-progress stop. Code-4/5 stops immediately rather than creeping.
        max_runtime=max(250.0,min(450.0,100.0+alt.length/0.008))
        self.get_logger().info(
            f'REPLAN PASS: clearance-ranked path={alt.length:.3f} joint-rad; '
            f'adaptive maximum runtime='
            f'{max_runtime:.0f}s. Following via Servo JointJog.')
        result=self.follow(alt,stop_on_servo_collision=False,timeout=max_runtime)
        if result!='goal':
            raise RuntimeError('Replanned Servo path did not complete')
        actual=self.q()
        err=max(abs(actual[n]-goal[n]) for n in J)
        if err>.06:
            raise RuntimeError(f'Reached wrong joint target: max error={err:.4f} rad')
        xyz=self.fk(actual,'tool0')
        if xyz is None or not self.workspace.contains(xyz):
            raise RuntimeError(f'Final tool0 violates upper workspace: {xyz}')
        self.get_logger().info(f'PASS: target reached, max joint error={err:.4f} rad, '
                               f'final tool0 z={xyz[2]:.3f}m, '
                               f'min observed tool0 z={self.minimum_measured_tcp_z:.3f}m')
        info=self.last_follow_metrics or {}
        if info.get('kind')=='replanned':
            self.get_logger().info(
                f'REPLANNED MOTION METRICS: elapsed={info["elapsed_s"]:.1f}s, '
                f'Servo status-4 sampled duration≈{info["status4_s"]:.1f}s, '
                f'status-0 sampled duration≈{info["status0_s"]:.1f}s, '
                f'path={info["length_rad"]:.3f} joint-rad. '
                'Compare only across similar start/goal/obstacle trials.')
        self.get_logger().info('FINAL RESULT: PASS_RELAXED_UPPER_TCP_RRT_SERVO_REPLAN_CONTINUE (MOCK ONLY)')
        self.get_logger().info('Virtual obstacle remains visible until next run.')


def main():
    parser=argparse.ArgumentParser(description='Mock-only clearance-ranked RRTConnect + Servo JointJog integration')
    parser.add_argument('--min-z',type=float,default=0.40, help='tool0 minimum Z in base_link (m)')
    parser.add_argument('--max-z',type=float,default=1.25)
    parser.add_argument('--xmin',type=float,default=-1.0)
    parser.add_argument('--xmax',type=float,default=1.0)
    parser.add_argument('--ymin',type=float,default=-1.0)
    parser.add_argument('--ymax',type=float,default=1.0)
    parser.add_argument('--start',choices=['auto','bent-sim','real-snapshot'],default='auto')
    parser.add_argument('--constrained-only',action='store_true',
                        help='Comparison: use original OMPL TCP position-constrained sampling only')
    parser.add_argument('--no-optimize',action='store_true',
                        help='Baseline comparison: do not shorten/smooth paths')
    parser.add_argument('--execute-mock',action='store_true',
                        help='Opt in to simulated motion. Default runs planning only.')
    args,_=parser.parse_known_args()
    if os.environ.get('UR5_MOCK_ONLY_CONFIRM')!='YES':
        raise SystemExit('REFUSED: require UR5_MOCK_ONLY_CONFIRM=YES and disconnected physical UR5.')
    rclpy.init(args=[])
    workspace=UpperTCPWorkspace(args.xmin,args.xmax,args.ymin,args.ymax,args.min_z,args.max_z)
    node=Integration(workspace,args.start,args.constrained_only,not args.no_optimize)
    failed=False
    try:
        node.run(args.execute_mock)
    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted: commanding zero Servo joint jog.')
        failed=True
    except Exception as exc:
        node.get_logger().error(f'DEMO STOPPED: {type(exc).__name__}: {exc}')
        failed=True
    finally:
        try:
            node.halt()
        except Exception as exc:
            node.get_logger().error(f'Unable to complete Servo zero-command cleanup: {exc}')
            failed=True
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        raise SystemExit(1)


if __name__=='__main__':
    main()
