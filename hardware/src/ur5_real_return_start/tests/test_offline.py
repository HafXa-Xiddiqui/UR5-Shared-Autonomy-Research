"""Offline tests: extract pure functions from the ROS script without importing ROS."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace

src = Path(__file__).resolve().parents[1] / 'ur5_real_return_start' / 'main.py'
module = ast.parse(src.read_text())
keep = [node for node in module.body if isinstance(node, ast.FunctionDef) and
        node.name in {'max_joint_difference', 'resample_joint_trajectory'}]
ns = {'math': math, 'JOINTS': ('a', 'b', 'c', 'd', 'e', 'f')}
exec(compile(ast.Module(body=keep, type_ignores=[]), str(src), 'exec'), ns)
md = ns['max_joint_difference']
rs = ns['resample_joint_trajectory']
a = dict(zip(ns['JOINTS'], [0] * 6))
b = dict(zip(ns['JOINTS'], [0.34, -0.22, 0.01, 0.0, -0.11, 0.0]))
assert abs(md(a, b) - 0.34) < 1e-10
traj = SimpleNamespace(joint_names=list(ns['JOINTS']), points=[
    SimpleNamespace(positions=[0]*6),
    SimpleNamespace(positions=[0.34, -0.22, 0.01, 0.0, -0.11, 0.0])])
positions = list(rs(traj))
assert len(positions) > 10
assert all(md(x, y) <= 0.030001 for x, y in zip(positions, positions[1:]))
assert md(positions[-1], b) < 1e-10
try:
    list(rs(SimpleNamespace(joint_names=['x'], points=traj.points)))
    raise AssertionError('invalid joints not rejected')
except RuntimeError:
    pass
print('PASS: joint delta check, interpolation, end position, invalid joint list')
