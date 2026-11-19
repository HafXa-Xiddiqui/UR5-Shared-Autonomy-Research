"""Offline timing test: no ROS installation or physical robot required."""
import ast, math
from pathlib import Path
from types import SimpleNamespace
p=Path(__file__).resolve().parents[1] / 'ur5_real_return_start' / 'main.py'
s=p.read_text()
mod=ast.parse(s)
lookup={n.name:n for n in mod.body if isinstance(n,ast.FunctionDef)}
assert 'retime_small_return_trajectory' in lookup
assert 'check_return_trajectory_timing' in lookup
assert 'check_return_trajectory_timing(trajectory)' in s
assert 'old_duration, new_duration, factor = retime_small_return_trajectory(jt)' in s
assert 'self.validate_plan(jt, current, frozen_target)' in s
assert "input('Type exactly MOVE REAL UR5" in s
assert "with plan_file.open('x')" in s
assert "original_target_sha256" in s
assert "'scaled_joint_trajectory_controller'" in s
class Duration:
    def __init__(self,sec=0,nanosec=0): self.sec,self.nanosec=sec,nanosec
class Point:
    def __init__(self,t,idx):
        self.time_from_start=Duration(sec=int(t),nanosec=round((t-int(t))*1e9))
        self.positions=[idx*0.002,0,0,0,0,0]
        self.velocities=[0.024,0,0,0,0,0]
        self.accelerations=[0.08,0,0,0,0,0]
class Trajectory:
    def __init__(self):
        self.joint_names=list('abcdef')
        self.points=[Point(i*0.12,i) for i in range(12)]
ns={'math':math,'Duration':Duration,'JOINTS':tuple('abcdef'),
'MIN_RETURN_DURATION':6.0, 'MAX_RETURN_DURATION':120.0,
'RETURN_MAX_WAYPOINT_SPEED':0.04, 'RETURN_MAX_WAYPOINT_ACCEL':0.12,
'RETURN_MAX_SEGMENT_SPEED':0.03}
funcs=[lookup[n] for n in ('check_return_trajectory_timing','retime_small_return_trajectory')]
exec(compile(ast.Module(body=funcs,type_ignores=[]),str(p),'exec'),ns)
orig=Trajectory(); before=[list(pt.positions) for pt in orig.points]
t0,t1,scale=ns['retime_small_return_trajectory'](orig)
assert math.isclose(t0,1.32,abs_tol=1e-5) and t1 >= 6.0
assert scale>1 and [list(pt.positions) for pt in orig.points] == before
assert max(abs(v) for pt in orig.points for v in pt.velocities) < 0.04
assert max(abs(v) for pt in orig.points for v in pt.accelerations) < 0.12
stats=ns['check_return_trajectory_timing'](orig)
assert stats[0] >= 6 and stats[-1] < 0.03
# Refuse unretimed short paths at final validation.
try: ns['check_return_trajectory_timing'](Trajectory())
except RuntimeError as e: assert 'outside' in str(e)
else: raise AssertionError('Short timing incorrectly passed')
# Refuse bad source timestamps rather than silently fixing malformed plans.
bad=Trajectory(); bad.points[3].time_from_start=bad.points[2].time_from_start
try: ns['retime_small_return_trajectory'](bad)
except RuntimeError as e: assert 'timestamps' in str(e)
else: raise AssertionError('Duplicate timestamps incorrectly accepted')
# Refuse bad derivative fields.
bad=Trajectory(); bad.points[3].velocities=[float('nan')]*6
try: ns['retime_small_return_trajectory'](bad)
except RuntimeError as e: assert 'derivative' in str(e)
else: raise AssertionError('NaN velocity incorrectly accepted')
# Refuse any retiming that would need excessive time to meet caps.
bad=Trajectory(); bad.points[3].velocities=[12.0]*6
try: ns['retime_small_return_trajectory'](bad)
except RuntimeError as e: assert 'exceeds cap' in str(e)
else: raise AssertionError('Excessive duration incorrectly accepted')
print(f'PASS: duration {t0:.3f} -> {t1:.3f}s, positions unchanged, velocities/accelerations scaled, guards hold')
