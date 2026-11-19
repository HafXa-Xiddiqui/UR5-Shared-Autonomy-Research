"""ROS-free checks for the v1.4 FK-origin ranker. Run with PYTHONPATH=package/."""
from ur5_rrt_servo_relaxed.path import JointPath
from ur5_rrt_servo_relaxed.clearance import (
    normalized_sample_positions, box_point_distance, path_diversity,
    score_clearance, pick_best, MIN_START_POINT_PROXY_M,
)

J=('a','b','c')
short=JointPath([(0,0,0),(.4,0,0),(.8,0,0)],J,J)
wide=JointPath([(0,0,0),(.2,.3,0),(.5,.3,0),(.8,0,0)],J,J)
assert normalized_sample_positions(41)[0]==0.0
assert normalized_sample_positions(41)[-1]==1.0
assert normalized_sample_positions(41)[6]==0.15  # the old skipped prefix is included
assert path_diversity(short,wide)
assert not path_diversity(short,short)
assert box_point_distance((0,0,0),(0,0,0),.1)==0.0
assert abs(box_point_distance((.15,0,0),(0,0,0),.1)-.10)<1e-8
assert abs(box_point_distance((.15,.15,0),(0,0,0),.1)-2**.5*.1)<1e-8

# Short path goes close to the box in its FIRST 15%; longer path pulls away.
short_dist=[.055]*41
wide_dist=[.055]*41
for i in range(1,7):
    short_dist[i]=.001
    wide_dist[i]=.10
for i in range(7,41):
    short_dist[i]=.06
    wide_dist[i]=.12
short_s=score_clearance(short,short_dist)
wide_s=score_clearance(wide,wide_dist)
assert short_s.min_point_proxy_m==.001
assert short_s.low20_point_proxy_m<wide_s.low20_point_proxy_m
best,res=pick_best([short_s,wide_s])
assert best is wide and res is wide_s  # more clearance beats shorter length
assert short_s.start_point_proxy_m>=MIN_START_POINT_PROXY_M
assert len(score_clearance(short,[.06]*41).describe())>10
try:
    score_clearance(short,[.02]*8)
    raise AssertionError('Too few samples should be rejected')
except ValueError:
    pass
print('v1.4 offline clearance tests PASS')
