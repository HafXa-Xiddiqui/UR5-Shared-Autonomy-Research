"""Bounded failure-safe candidate search tests; not a ROS runtime test."""
from ur5_rrt_servo_relaxed.search_policy import (
    planning_modes, should_stop_search, MAX_SEARCH_ATTEMPTS,
    MAX_ABSOLUTE_PATH_LENGTH_RAD)
from ur5_rrt_servo_relaxed.path import JointPath
from ur5_rrt_servo_relaxed.clearance import (score_clearance, eligibility_reasons, pick_best)

assert planning_modes(False,True)==('joint-space + independent TCP validation',)
assert planning_modes(False,False)==('joint-space + independent TCP validation', 'TCP-constrained')
assert planning_modes(True,True)==('TCP-constrained',)
assert MAX_SEARCH_ATTEMPTS>8
assert MAX_ABSOLUTE_PATH_LENGTH_RAD==6.5
assert not should_stop_search(4,0)
assert not should_stop_search(5,2)
assert not should_stop_search(6,1)
assert should_stop_search(6,2)

# Synthetic candidate #2 resembles the logged 4.708-rad path: it is
# collision-free but approaches the obstacle within the first 20%, and must
# remain ineligible. The #5+ candidates model future, newly sampled routes.
J=('j1','j2','j3')
def path(length):
    return JointPath([(0.,0.,0.),(length,0.,0.)],J,J)
def profile(early_dip, gain, minimum):
    first=[0.144,0.144-early_dip,0.144+gain]
    early=[first[0]+(first[1]-first[0])*i/4 for i in range(5)]
    early += [first[1]+(first[2]-first[1])*i/4 for i in range(1,5)]
    return early+[0.2]*31+[minimum]
unsafe=score_clearance(path(4.708),profile(.032,.024,.113))
assert any('initial path approaches' in msg for msg in eligibility_reasons(unsafe,3.0))
good1=score_clearance(path(3.8),profile(0,.11,.142))
good2=score_clearance(path(4.2),profile(0,.10,.141))
assert not eligibility_reasons(good1,3.8)
assert not eligibility_reasons(good2,3.8)
selected,_=pick_best([unsafe,good1,good2])
assert selected in (good1.path, good2.path)
print('Expanded mock-only candidate search tests PASS')
