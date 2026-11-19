"""Offline ranking behavioral checks; does not prove a safe physical clearance."""
import math
from ur5_rrt_servo_relaxed.path import JointPath
from ur5_rrt_servo_relaxed.clearance import (
    score_clearance, pick_best, eligibility_reasons,
    balanced_cost, turning_score, MIN_PATH_POINT_PROXY_M,
    MAX_PATH_LENGTH_RATIO, MAX_EARLY_DIP_M, MAX_ABSOLUTE_PATH_LENGTH_RAD,
)

J=('a','b','c')
def straight(length):
    return JointPath([(0.,0.,0.),(length,0.,0.)],J,J)

def profile(start, early_gain, minimum):
    ds=[start+early_gain*i/8 for i in range(9)]
    ds += [max(start+early_gain,minimum+.03)]*32
    ds[22]=minimum
    return ds

# Match user's v1.5.2 runtime pattern: two eligible routes with different
# lengths and acceptable FK point-proxies. Prior ranker picked 3.884rad simply
# because its min-point proxy was 14.7cm rather than 7.6cm.
short=score_clearance(straight(2.190),profile(.147,.058,.076))
long=score_clearance(straight(3.884),profile(.147,.270,.147))
assert not eligibility_reasons(short,1.072)
assert not eligibility_reasons(long,1.072)
assert pick_best([long,short])[0] is short.path
assert balanced_cost(short,2.190)[0] < balanced_cost(long,2.190)[0]

# However, prefer longer when a short path barely clears the original (still
# mandatory) 5cm FK-origin heuristic and the alternative has much more margin.
near_limit=score_clearance(straight(2.0),profile(.145,.010,.051))
roomy=score_clearance(straight(2.5),profile(.145,.055,.120))
assert not eligibility_reasons(near_limit,2.0)
assert not eligibility_reasons(roomy,2.0)
assert pick_best([near_limit,roomy])[0] is roomy.path

# Smoothness only contributes to preference among already eligible paths:
# The straight path has no turns, while an equal-length polyline turns.
turning=JointPath([(0,0,0),(.35,0,0),(.35,.35,0),(.70,.35,0)],J,J)
straight_same=straight(turning.length)
assert turning_score(straight_same)<1e-7
assert turning_score(turning)>0.01
p1=score_clearance(turning,profile(.145,.02,.11))
p2=score_clearance(straight_same,profile(.145,.02,.11))
assert not eligibility_reasons(p1,p1.path.length)
assert not eligibility_reasons(p2,p2.path.length)
assert pick_best([p1,p2])[0] is p2.path

# Existing hard gates are unchanged and too-close paths still fail.
assert math.isclose(MIN_PATH_POINT_PROXY_M,.050)
assert math.isclose(MAX_EARLY_DIP_M,.0075)
assert math.isclose(MAX_PATH_LENGTH_RATIO,4.0)
assert math.isclose(MAX_ABSOLUTE_PATH_LENGTH_RAD,6.5)
unsafe=score_clearance(straight(1.5),profile(.145,.010,.049))
assert eligibility_reasons(unsafe,1.5)
assert pick_best([long,short])[0] is short.path
try:
    pick_best([unsafe])
    raise AssertionError('must fail closed')
except ValueError as e:
    assert 'remains stopped' in str(e)

print('v1.6 balanced ranking, logged-case, smoothness and hard-gate tests PASS')
