"""Regression for user log: ineligible 1.292rad must not veto 5.782rad route."""
from ur5_rrt_servo_relaxed.path import JointPath
from ur5_rrt_servo_relaxed.clearance import (
    score_clearance, eligibility_reasons, pick_best,
    clearance_qualified_reference_length,
    clearance_escape_reasons, MAX_PATH_LENGTH_RATIO)

J=('a','b','c')
def make_route(length, start, earlyend, wholemin):
    path=JointPath([(0,0,0),(length,0,0)],J,J)
    distances=[start+(earlyend-start)*i/8 for i in range(9)] + [.25]*32
    distances[25]=wholemin
    return score_clearance(path,distances)

# Shorter candidate actually approaches obstacle, fails the escape gates.
short=make_route(1.292,.158,.085,.042)
long=make_route(5.782,.158,.462,.158)
assert clearance_escape_reasons(short)
assert not clearance_escape_reasons(long)
assert long.path.length/short.path.length > MAX_PATH_LENGTH_RATIO
qref=clearance_qualified_reference_length([short,long])
assert abs(qref-5.782)<1e-9
assert not eligibility_reasons(long,qref)
path,_=pick_best([short,long]); assert path is long.path
# No qualifying candidates -> fail rather than forcing a too-close route.
try:
    pick_best([short])
    raise AssertionError('must fail closed')
except ValueError as e:
    assert 'robot remains stopped' in str(e)
# Still reject a 7rad alternative regardless of its pretty FK-point clearance.
very_long=make_route(7.0,.158,.46,.158)
assert clearance_escape_reasons(very_long)
print('v1.8.1 qualified-length reference PASS')

# Exact numerical summary of the ten candidates in the user-provided v1.8 log.
from ur5_rrt_servo_relaxed.clearance import ClearanceResult
lengths=[1.292,3.008,2.474,3.080,6.011,2.788,6.217,2.918,5.782,3.219]
minima=[.042,.102,.133,.050,.040,.075,.075,.078,.158,.020]
earlymins=[.086,.102,.133,.050,.040,.075,.075,.078,.158,.020]
early_dips=[.073,.056,.025,.109,.118,.084,.083,.081,.0,.138]
early_gains=[-.073,.010,.024,-.044,.050,-.072,.195,.025,.304,-.131]
actual=[]
for i,length in enumerate(lengths):
    path=JointPath([(0,0,0),(length,0,0)],J,J)
    actual.append(ClearanceResult(
        path=path, min_point_proxy_m=minima[i], low20_point_proxy_m=.12,
        early_mean_point_proxy_m=.12, start_point_proxy_m=.158,
        early_gain_m=early_gains[i], score_m=.10,
        early_min_point_proxy_m=earlymins[i], early_dip_m=early_dips[i]))
ref=clearance_qualified_reference_length(actual)
assert abs(ref-5.782)<1e-9
eligible_indices=[i+1 for i,r in enumerate(actual) if not eligibility_reasons(r,ref)]
assert eligible_indices==[9], eligible_indices
chosen,_=pick_best(actual)
assert abs(chosen.length-5.782)<1e-9
print('v1.8.1 ten-candidate user-log replay PASS')
