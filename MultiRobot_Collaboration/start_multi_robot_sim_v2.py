#!/usr/bin/env python3
"""Single-command supervisor including global TF for UR5 + UR7e Gazebo/MoveIt.

Run in the MultiRobot_Collaboration project root (or anywhere beneath it):
    python3 start_multi_robot_sim.py

Stops only processes it launched on Ctrl+C. Never launches physical UR drivers.
"""

import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT_NAME = 'MultiRobot_Collaboration'
DOMAIN = '47'
STARTUP_TIMEOUT = 60


def root_dir():
    p = Path(__file__).resolve().parent
    if (p / 'collaborative_robot_cell_dynamic' / 'launch_dynamic_scene.sh').exists():
        return p
    for parent in Path.cwd().resolve().parents:
        if (parent / 'collaborative_robot_cell_dynamic' / 'launch_dynamic_scene.sh').exists():
            return parent
    if (Path.cwd() / 'collaborative_robot_cell_dynamic' / 'launch_dynamic_scene.sh').exists():
        return Path.cwd()
    raise RuntimeError(f'Put this script in the {ROOT_NAME} directory.')


class Supervisor:
    def __init__(self, root):
        self.root = root
        self.env = os.environ.copy()
        self.env['ROS_DOMAIN_ID'] = DOMAIN
        self.env['PYTHONUNBUFFERED'] = '1'
        self.logs = root / 'multi_robot_shared_autonomy' / 'logs'
        self.logs.mkdir(parents=True, exist_ok=True)
        self.children = []
        self.stopping = False

    def run(self, args, timeout=18, check=True, quiet=False):
        try:
            p = subprocess.run(args, cwd=self.root, env=self.env,
                               capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            if check:
                raise RuntimeError(f'Timed out: {" ".join(args)}')
            return None
        if check and p.returncode != 0:
            raise RuntimeError(f'Command failed ({p.returncode}): {" ".join(args)}\n{p.stdout}\n{p.stderr}')
        if not quiet and p.stdout.strip():
            print(p.stdout.strip(), flush=True)
        return p

    def start(self, label, args, cwd=None):
        f = open(self.logs / (label + '.log'), 'w', buffering=1)
        proc = subprocess.Popen(args, cwd=cwd or self.root, env=self.env,
                                stdin=subprocess.DEVNULL, stdout=f,
                                stderr=subprocess.STDOUT, start_new_session=True)
        self.children.append((label, proc, f))
        print(f'[START] {label} (PID {proc.pid}) | log: {self.logs / (label + ".log")}', flush=True)
        return proc

    def wait_for(self, label, predicate, timeout=STARTUP_TIMEOUT):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for name, proc, _ in self.children:
                if proc.poll() is not None:
                    raise RuntimeError(f'{name} exited unexpectedly (code {proc.returncode}); read {self.logs / (name + ".log")}')
            try:
                ready = predicate()
            except RuntimeError:
                raise
            except Exception:
                ready = False
            if ready:
                print(f'[OK] {label}', flush=True)
                return
            time.sleep(1)
        raise RuntimeError(f'Timeout waiting for {label}; inspect logs in {self.logs}')

    def node_counts(self):
        p = self.run(['ros2', 'node', 'list'], check=False, quiet=True, timeout=12)
        if p is None or p.returncode:
            return {}
        names = p.stdout.splitlines()
        return {n: names.count(n) for n in ('/ur5/controller_manager', '/ur7e/controller_manager')}

    def duplicate_check(self):
        counts = self.node_counts()
        duplicates = {n: c for n, c in counts.items() if c > 1}
        if duplicates:
            raise RuntimeError(
                f'Duplicate controller managers detected: {duplicates}. '
                'Stop old Gazebo instances and retry. This launcher will NOT kill unrelated processes.'
            )
        return counts

    def controller_state(self, robot, controller):
        p = self.run(['ros2', 'control', 'list_controllers', '-c', f'/{robot}/controller_manager'],
                     timeout=12, check=False, quiet=True)
        if p is None or p.returncode:
            return None
        for line in p.stdout.splitlines():
            parts = line.split()
            if parts and parts[0] == controller:
                return parts[-1]
        return None

    def service_exists(self, service):
        p = self.run(['ros2', 'service', 'list'], timeout=12, check=False, quiet=True)
        return p is not None and p.returncode == 0 and service in p.stdout.splitlines()

    def topic_publishes(self, topic, timeout=6):
        # `ros2 topic echo --once` must receive actual data, not just find a topic name.
        p = self.run(['ros2', 'topic', 'echo', topic, '--once'],
                     timeout=timeout, check=False, quiet=True)
        return p is not None and p.returncode == 0 and 'name:' in p.stdout

    def load_controller(self, robot, controller, config=None):
        state = self.controller_state(robot, controller)
        if state == 'active':
            print(f'[OK] {robot}/{controller} already active', flush=True)
            return
        if state == 'inactive':
            self.run(['ros2', 'control', 'switch_controllers', '-c', f'/{robot}/controller_manager',
                      '--activate', controller], timeout=20)
        elif state is not None:
            raise RuntimeError(f'{robot}/{controller} is {state}; inspect controller manager logs')
        else:
            args = ['ros2', 'run', 'controller_manager', 'spawner', controller,
                    '-c', f'/{robot}/controller_manager', '-n', f'/{robot}']
            if config:
                args += ['--param-file', str(config.resolve())]
            self.run(args, timeout=30)
        self.wait_for(f'{robot}/{controller} active',
                      lambda: self.controller_state(robot, controller) == 'active', timeout=12)

    def stop(self):
        if self.stopping:
            return
        self.stopping = True
        print('\n[STOP] Stopping processes launched by this script...', flush=True)
        for _, proc, _ in reversed(self.children):
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + 7
        for _, proc, _ in reversed(self.children):
            if proc.poll() is None:
                try:
                    proc.wait(timeout=max(0.1, deadline - time.monotonic()))
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                # Do not SIGKILL shared ROS processes: report remnants instead.
                print(f'[WARN] PID {proc.pid} may still be running; inspect manually.', flush=True)
        for _, _, f in self.children:
            f.close()
        print('[STOP] Supervisor finished.', flush=True)

    def launch(self):
        dyn = self.root / 'collaborative_robot_cell_dynamic'
        scripts = self.root / 'multi_robot_shared_autonomy' / 'scripts'
        moveit_launch = self.root / 'multi_robot_shared_autonomy' / 'launch' / 'dual_moveit.launch.py'
        required = [dyn / 'launch_dynamic_scene.sh', scripts / 'combined_joint_states.py',
                    scripts / 'import_gazebo_scene.py', moveit_launch,
                    dyn / 'config' / 'ur5_trajectory_fixed.yaml',
                    dyn / 'config' / 'ur7e_trajectory_fixed.yaml']
        missing = [str(x) for x in required if not x.is_file()]
        if missing:
            raise RuntimeError('Missing required files:\n' + '\n'.join(missing))

        print('=== UR5 + UR7e simulation launcher (SIMULATION ONLY) ===')
        print(f'Project: {self.root}\nROS_DOMAIN_ID={DOMAIN}\n')
        counts = self.duplicate_check()
        if any(counts.values()):
            raise RuntimeError(
                'Existing controller managers detected. An old simulation may still be running. '
                'Stop it first; this script will not create a second Gazebo instance.'
            )

        self.start('gazebo', ['bash', str(dyn / 'launch_dynamic_scene.sh')], cwd=dyn)
        def managers_ready():
            counts = self.duplicate_check()
            return all(counts.get(n) == 1 for n in
                       ('/ur5/controller_manager', '/ur7e/controller_manager'))

        self.wait_for('one controller manager per robot', managers_ready)
        self.start('clock_bridge', ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                                    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

        for robot in ('ur5', 'ur7e'):
            manager = f'/{robot}/controller_manager'
            for name, value in (
                ('joint_state_broadcaster.type', 'joint_state_broadcaster/JointStateBroadcaster'),
                ('joint_trajectory_controller.type', 'joint_trajectory_controller/JointTrajectoryController'),
            ):
                self.run(['ros2', 'param', 'set', manager, name, value])
            self.load_controller(robot, 'joint_state_broadcaster')
            self.load_controller(robot, 'joint_trajectory_controller',
                                 dyn / 'config' / f'{robot}_trajectory_fixed.yaml')

        self.wait_for('UR5 + UR7e publishing joint states',
                      lambda: self.topic_publishes('/ur5/joint_states') and
                              self.topic_publishes('/ur7e/joint_states'), timeout=35)

        self.start('combined_joint_states', ['python3', str(scripts / 'combined_joint_states.py'),
                                              '--ros-args', '-p', 'use_sim_time:=true'])
        self.wait_for('combined /joint_states data', lambda: self.topic_publishes('/joint_states'), timeout=35)

        # One authoritative global TF tree from the combined model.
        # The per-robot RSPs in launch_dynamic_scene.sh must have their TF
        # remapped to /ur5/tf_local and /ur7e/tf_local as previously configured.
        combined_urdf = self.root / 'multi_robot_shared_autonomy' / 'config' / 'dual_robot.urdf'
        if not combined_urdf.is_file():
            raise RuntimeError(f'Missing combined global TF model: {combined_urdf}')
        launcher_text = (dyn / 'launch_dynamic_scene.sh').read_text()
        if 'tf_static_local' not in launcher_text or 'tf_local' not in launcher_text:
            raise RuntimeError('Dynamic Gazebo launcher still publishes conflicting global TF. '
                               'Apply prior per-robot /tf remappings before using this supervisor.')
        nodes = self.run(['ros2','node','list'], check=False, quiet=True, timeout=10)
        if nodes is not None and '/dual_robot_state_publisher' in nodes.stdout.splitlines():
            raise RuntimeError('Existing global TF publisher detected; stop the old publisher before launch')
        self.start('global_robot_tf', [
            'ros2','run','robot_state_publisher','robot_state_publisher',
            str(combined_urdf),'--ros-args','-p','use_sim_time:=true',
            '-r','__node:=dual_robot_state_publisher'])
        def global_tf_ready():
            response = self.run(['ros2', 'node', 'list'], check=False,
                                quiet=True, timeout=10)
            return (response is not None and response.returncode == 0 and
                    response.stdout.splitlines().count('/dual_robot_state_publisher') == 1)
        self.wait_for('one global robot TF publisher', global_tf_ready, timeout=22)

        self.start('moveit', ['ros2', 'launch', str(moveit_launch)])
        self.wait_for('MoveIt /apply_planning_scene service',
                      lambda: self.service_exists('/apply_planning_scene'), timeout=60)
        self.wait_for('MoveIt /compute_ik service',
                      lambda: self.service_exists('/compute_ik'), timeout=20)
        parameter = self.run(['ros2','param','get','/move_group',
                            'robot_description_kinematics.ur5_arm.kinematics_solver'],
                            timeout=12,check=False,quiet=True)
        if parameter is None or 'KDLKinematicsPlugin' not in parameter.stdout:
            raise RuntimeError('UR5 KDL IK solver not loaded; check dual_moveit.launch.py')
        print('[OK] UR5 KDL inverse kinematics configured', flush=True)
        self.duplicate_check()
        print('[IMPORT] Gazebo collision objects -> MoveIt', flush=True)
        self.run(['python3', str(scripts / 'import_gazebo_scene.py')], timeout=35)
        print('[VALIDATE] Current combined robot state', flush=True)
        self.run(['python3', str(scripts / 'check_dual_robot_collisions.py')], timeout=35)
        self.duplicate_check()

        print('\n' + '=' * 65)
        print('READY — Gazebo, controllers, global TF, KDL IK, MoveIt and scene verified.')
        print('Run planning-only experiments in another terminal (ROS_DOMAIN_ID=47).')
        print('Press Ctrl+C HERE to stop only the processes launched here.')
        print(f'Logs: {self.logs}')
        print('=' * 65 + '\n', flush=True)
        while True:
            time.sleep(2)
            self.duplicate_check()
            for name, proc, _ in self.children:
                if proc.poll() is not None:
                    raise RuntimeError(f'{name} stopped. Read {self.logs / (name + ".log")}')


def main():
    # User must launch from a ROS 2 Jazzy-sourced shell.
    if not os.environ.get('AMENT_PREFIX_PATH'):
        print('ERROR: First run: source /opt/ros/jazzy/setup.bash', file=sys.stderr)
        return 2
    root = root_dir()
    supervisor = Supervisor(root)
    try:
        supervisor.launch()
        return 0
    except KeyboardInterrupt:
        return 0
    except Exception as e:
        print(f'\n[ERROR] {e}', file=sys.stderr, flush=True)
        return 1
    finally:
        supervisor.stop()


if __name__ == '__main__':
    sys.exit(main())
