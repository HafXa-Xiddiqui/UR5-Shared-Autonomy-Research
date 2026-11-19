"""Pure-Python TCP region tests, incl. short-lookahead margin assumptions."""
from ur5_rrt_servo_relaxed.workspace import UpperTCPWorkspace

w=UpperTCPWorkspace()
assert w.contains((0.153,-0.527,0.601))  # verified offline snapshot FK from user's log
assert w.contains((0,0,0.4))
assert w.contains((0,0,1.25))
assert not w.contains((0,0,0.39999))
assert not w.contains((0,0,1.25001))
assert not w.contains((1.01,0,.7))
assert not w.contains((0,-1.01,.7))
assert w.contains((0,0,.45),margin=.01)
assert not w.contains((0,0,.408),margin=.01)
assert not w.contains((0,0,.449),margin=.050)
assert not w.contains((float('nan'),0,.6))
assert not w.contains((0,0,float('inf')))
for bad in ((-1,-1,0,1,.4,1.25),(-1,1,0,0,.4,1.25),(-1,1,-1,1,1.3,.4)):
    try: UpperTCPWorkspace(*bad)
    except ValueError: pass
    else: raise AssertionError('must reject invalid bounds')
print('Upper TCP workspace offline geometry tests PASS')
