"""Optimizer geometric proposal tests; no ROS installation required."""
import math
from ur5_rrt_servo_relaxed.path import JointPath
from ur5_rrt_servo_relaxed.optimization import shortcut_path, smooth_path,SHORTCUT_ARCS

N=('a','b','c','d','e','f')
def path():
    return JointPath([(0,0,0,0,0,0),(0,1,0,0,0,0),
                      (1,1,0,0,0,0),(1,0,0,0,0,0)],N,N)

def test_shortcut_keeps_endpoints_and_shortens():
    original=path()
    candidate=shortcut_path(original,.2,.8)
    assert candidate.points[0]==original.points[0]
    assert candidate.points[-1]==original.points[-1]
    assert candidate.length < original.length

def test_smooth_keeps_endpoints_and_reasonable_length():
    original=path()
    candidate=smooth_path(original)
    assert candidate.points[0]==original.points[0]
    assert candidate.points[-1]==original.points[-1]
    assert candidate.length < original.length
    assert candidate.length > .15

def test_no_early_shortcut_ranges():
    assert len(SHORTCUT_ARCS)==8
    assert all(a>=.20 and a < b for a,b in SHORTCUT_ARCS)

def test_invalid_shortcut_rejected():
    try:
        shortcut_path(path(),.8,.3)
    except ValueError:
        return
    assert False
