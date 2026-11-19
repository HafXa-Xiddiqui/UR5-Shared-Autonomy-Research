"""Structural checks; DOES NOT replace live ROS integration testing."""
import ast
from pathlib import Path
s=(Path(__file__).resolve().parents[1]/'ur5_rrt_servo_relaxed'/'main.py').read_text()
t=ast.parse(s)
cls=next(n for n in t.body if isinstance(n,ast.ClassDef) and n.name=='Integration')
fn={n.name:n for n in cls.body if isinstance(n,ast.FunctionDef)}
assert "strategy=='TCP-constrained' else Constraints()" in s
assert 'self.verify_path_workspace(path' in s
assert "planning_modes(self.constrained_only, prefer_joint_only)" in s
assert "from .search_policy import planning_modes" in s
assert 'self.constrained_only' in s
assert 'req.constraints=self.workspace_constraints' in s
assert 'self.verify_path_workspace(path' in s
assert 'self.guard_servo_workspace(q,proposal)' in s
assert 'self.reset_mock(planned_start)' in s
assert "if not plugins or any(p!='mock_components/GenericSystem' for p in plugins)" in s
assert 'self.minimum_measured_tcp_z' in s
assert 'def run(self,execute):' in s
run=fn['run']
functions=[n.func.attr for n in ast.walk(run) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)]
assert 'reset_mock' in functions
assert 'choose_start' in functions
assert 'clearance_replan' in functions
assert 'follow' in functions
print('Upper workspace integration structural tests PASS')
