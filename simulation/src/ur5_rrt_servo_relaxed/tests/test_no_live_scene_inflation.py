"""Structural regression: the ranker must never publish enlarged obstacles."""
from pathlib import Path
import ast
s=(Path(__file__).resolve().parents[1]/'ur5_rrt_servo_relaxed'/'main.py').read_text()
tree=ast.parse(s)
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Integration')
ranker=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='clearance_replan')
updates=[n for n in ast.walk(ranker) if isinstance(n,ast.Call)
         and isinstance(n.func,ast.Attribute) and n.func.attr=='edit_object']
assert not updates, 'clearance_replan must not modify collision geometry in live MoveIt scene'
assert 'normalized_sample_positions(41,start=0.0)' in s
assert 'return \'blocked\'' in s
assert 'BEFORE obstacle insertion' in s
assert 'REPLAN SAFETY STOP' in s
print('v1.4 no-live-scene-inflation regression PASS')
