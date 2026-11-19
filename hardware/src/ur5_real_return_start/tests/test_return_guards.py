"""Offline tests for saved-path roundtrip and basic protective interlocks.
Does NOT exercise real ROS services or physical hardware.
"""
import ast
import math
from pathlib import Path
from types import SimpleNamespace

src = Path(__file__).resolve().parents[1] / 'ur5_real_return_start' / 'main.py'
s = src.read_text()
mod = ast.parse(s)
assert 'real_start_candidate.json' in s
assert 'real_return_to_start_plan.json' in s
assert 'if drift > MAX_START_DRIFT' not in s   # specific prepared-pose check not reused
assert 'if start_drift > 0.010' in s
assert "if plan.get('original_target_sha256') != frozen_digest" in s
assert 'self.require_real_robot()' in s
assert 'self.require_operational(stable=True)' in s
assert 'self.execute(robot_trajectory, current, frozen_target)' in s
assert 'self.validate_plan(jt, current, frozen_target)' in s
assert 'if plan_file.exists():' in s
assert 'self.restore_trajectory(self.stored_trajectory(robot_trajectory))' in s
assert "input('Type exactly MOVE REAL UR5" in s
assert "with plan_file.open('x')" in s
assert 'MAX_TRAJECTORY_ENVELOPE = 0.18' in s
assert 'MAX_TRAJECTORY_LENGTH = 0.40' in s
assert 'MAX_DELTA = 0.12' in s
assert 'VELOCITY_SCALING = 0.015' in s

class Duration:
    def __init__(self, sec=0, nanosec=0):
        self.sec, self.nanosec = sec, nanosec
class JointTrajectory:
    def __init__(self):
        self.joint_names=[]
        self.points=[]
class JointTrajectoryPoint:
    def __init__(self):
        self.positions=[]
        self.velocities=[]
        self.accelerations=[]
        self.effort=[]
        self.time_from_start=Duration()

cls = next(n for n in mod.body if isinstance(n, ast.ClassDef) and n.name == 'RealStart')
methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in {'stored_trajectory', 'restore_trajectory'}]
# Remove decorator to make functions standalone in offline namespace.
for n in methods:
    n.decorator_list=[]
ns = {'math': math, 'JOINTS': ('a','b','c','d','e','f'), 'Duration':Duration,
      'JointTrajectory':JointTrajectory, 'JointTrajectoryPoint':JointTrajectoryPoint,
      'RuntimeError':RuntimeError}
exec(compile(ast.Module(body=methods, type_ignores=[]), str(src), 'exec'), ns)
orig = JointTrajectory()
orig.joint_names = list(ns['JOINTS'])
for t, offset in [(0,0.0), (5_000_000_000, 0.0209)]:
    p=JointTrajectoryPoint()
    p.positions=[offset,0,0,0,0,0]
    p.velocities=[0]*6
    p.accelerations=[0]*6
    p.time_from_start=Duration(sec=t//10**9,nanosec=t%10**9)
    orig.points.append(p)
record=ns['stored_trajectory'](SimpleNamespace(joint_trajectory=orig))
restored=ns['restore_trajectory'](record)
assert restored.points[1].positions[0] == 0.0209
assert restored.points[1].time_from_start.sec == 5
bad=dict(record)
bad['points']=[dict(p) for p in record['points']]
bad['points'][1]['time_ns']=1_000_000_000
try:
    ns['restore_trajectory'](bad)
    raise AssertionError('Too-short timing not refused')
except RuntimeError:
    pass
bad=dict(record)
bad['joint_names']=['wrong']*6
try:
    ns['restore_trajectory'](bad)
    raise AssertionError('Invalid joints not refused')
except RuntimeError:
    pass
print('PASS: frozen-target checks, supervised execution guard, saved trajectory roundtrip, timing and joint validation')
