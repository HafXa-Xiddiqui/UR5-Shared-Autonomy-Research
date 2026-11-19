"""Deterministic joint-polyline shortcutting and smoothing for MOCK planning.

No ROS imports; outputs are proposed geometry ONLY. Actual acceptance requires
MoveIt's original-scene collision check, TCP workspace check and existing
whole-path early-escape and clearance heuristics in the integration runner.
"""
import math
from .path import JointPath
from .clearance import normalized_sample_positions

# Eight bounded shortcut proposals; preserve at least the first 20% of the
# currently selected route so the original initial escape direction remains.
SHORTCUT_ARCS = (
    (.20, .90), (.25, .80), (.30, .95), (.35, .85),
    (.20, .65), (.40, .95), (.30, .72), (.55, .95),
)


def shortcut_path(path, start_fraction, end_fraction):
    """Replace an interior path interval with a straight joint-space chord.

    All original waypoints outside the interval are preserved exactly. The
    result is not necessarily collision free; MUST be independently validated.
    """
    a, b = float(start_fraction), float(end_fraction)
    if not (0.0 <= a < b <= 1.0 and b-a >= .10):
        raise ValueError('Invalid shortcut interval')
    sa, sb = a*path.length, b*path.length
    prefix=[q for q,arc in zip(path.points,path.cumulative) if arc < sa-1e-9]
    suffix=[q for q,arc in zip(path.points,path.cumulative) if arc > sb+1e-9]
    pts=prefix+[path.at(sa),path.at(sb)]+suffix
    pts=deduplicate(pts)
    return JointPath(pts,path.robot_names,path.robot_names)


def deduplicate(pts):
    clean=[]
    for q in pts:
        p=tuple(float(x) for x in q)
        if not clean or math.dist(clean[-1],p)>1e-8:
            clean.append(p)
    return clean


def smooth_path(path, samples=51, factor=.45):
    """Propose bounded Laplacian corner rounding, preserving start/goal.

    The coarse resampling makes corner rounding meaningful even on a 200+ point
    OMPL path.  This is NOT velocity/acceleration time parameterization.
    """
    if samples < 21 or samples > 101 or not (0.0 < factor <= .50):
        raise ValueError('Invalid smoothing parameters')
    sampled=[path.at(path.length*f) for f in normalized_sample_positions(samples)]
    modified=[sampled[0]]
    for i in range(1,len(sampled)-1):
        before,cur,after=sampled[i-1],sampled[i],sampled[i+1]
        target=tuple((1-factor)*c+factor*.5*(a+b)
                     for a,c,b in zip(before,cur,after))
        # Limit each rounded point to <=0.020 joint-rad displacement.
        displacement=math.dist(cur,target)
        scale=min(1.0,.020/max(1e-12,displacement))
        modified.append(tuple(c+scale*(t-c) for c,t in zip(cur,target)))
    modified.append(sampled[-1])
    return JointPath(deduplicate(modified),path.robot_names,path.robot_names)
