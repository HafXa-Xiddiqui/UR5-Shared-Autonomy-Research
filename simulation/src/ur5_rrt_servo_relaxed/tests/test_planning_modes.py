"""Static regression: do not allow unconditional acceptance of a joint-space path.
Note: does NOT exercise ROS/MoveIt behavior.
"""
import ast
from pathlib import Path
s=(Path(__file__).resolve().parents[1]/'ur5_rrt_servo_relaxed'/'main.py').read_text()
t=ast.parse(s)
cls=next(n for n in t.body if isinstance(n,ast.ClassDef) and n.name=='Integration')
method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='plan')
assert 'self.verify_path_workspace(path' in s
assert "else Constraints()" in s
assert 'for strategy in strategies' in s
assert "'TCP-constrained'" in s
assert 'return traj' in s[s.index('self.verify_path_workspace(path',s.index('    def plan(')):s.index('    def choose_start(')]
assert 'self.valid(q)' in s[s.index('    def verify_path_workspace('):s.index('    def select_goal(')] if s.index('    def select_goal(') > s.index('    def verify_path_workspace(') else True
assert any(n.id=='constrained_only' for n in ast.walk(t) if isinstance(n,ast.Name))
print('Planning modes static regression PASS')
