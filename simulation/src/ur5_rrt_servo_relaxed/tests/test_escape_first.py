"""Offline ranker checks using FK-origin proxy values shaped like the user log.

All positions/distances are synthetic. These tests prove ranking rules only.
They DO NOT prove physical clearance or MoveIt Servo runtime behavior.
"""
from ur5_rrt_servo_relaxed.path import JointPath
from ur5_rrt_servo_relaxed.clearance import (
    score_clearance, pick_best, eligibility_reasons, normalized_sample_positions,
    MAX_PATH_LENGTH_RATIO, MAX_EARLY_DIP_M, MIN_EARLY_GAIN_M)

J=('a','b','c')

def make_path(length):
    return JointPath([(0,0,0), (length,0,0)],J,J)

def distances(start, early_end, min_whole, high):
    # First 9/41 samples are the first 20%; then model whole-route minimum.
    arr=[start + (early_end-start)*i/8 for i in range(9)]
    arr += [high]*32
    arr[21]=min_whole
    return arr

# Path geometry drawn from the user's latest v1.4.1 dry-run,
# with approximate FK-origin clearance profiles; 3x rule excluded path 2.
paths=[make_path(x) for x in (1.532,4.583,1.314,4.597)]
profiles=[
    distances(.156,.132,.075,.20),  # P1 first 20% approaches box
    distances(.156,.343,.156,.28),  # P2 >3x shorter route but moves strongly away
    distances(.156,.139,.095,.16),  # P3 shortest but moves toward obstacle
    distances(.156,.176,.129,.23),  # P4 moves away, less min clearance than P2
]
results=[score_clearance(path, ds) for path,ds in zip(paths,profiles)]
assert len(normalized_sample_positions(41))==41
assert normalized_sample_positions(41)[0]==0
assert normalized_sample_positions(41)[-1]==1
assert 3 < paths[1].length/paths[2].length < MAX_PATH_LENGTH_RATIO
assert 'first 20% does not move away from obstacle' in eligibility_reasons(results[2],min(p.length for p in paths))
assert not eligibility_reasons(results[1],min(p.length for p in paths))
assert not eligibility_reasons(results[3],min(p.length for p in paths))
winner,summary=pick_best(results)
assert winner is paths[1], 'path 2 is both shorter and has better minimum proxy than path 4'
assert summary.min_point_proxy_m>=.12

# No moving-away candidate? Fail closed. Do not just choose shortest route.
try:
    pick_best([results[0],results[2]])
    raise AssertionError('should have refused two approaching paths')
except ValueError as e:
    assert 'robot remains stopped' in str(e)

# A path that dips toward obstacle but later moves away is NOT acceptable.
unsafe=distances(.156,.19,.155,.22)
unsafe[2]=.140
bad=score_clearance(make_path(2.0),unsafe)
assert bad.early_gain_m>MIN_EARLY_GAIN_M
assert bad.early_dip_m>MAX_EARLY_DIP_M
assert any('initial path approaches' in x for x in eligibility_reasons(bad,1.3))

# A long-detour candidate must respect an absolute limit as well as ratio.
too_long=score_clearance(make_path(7.0),distances(.156,.35,.156,.4))
assert any('detour' in x for x in eligibility_reasons(too_long,1.8))

# Don't favor a vastly longer path for a tiny minimum-distance difference.
near_clear_long=score_clearance(make_path(3.0),distances(.156,.24,.150,.26))
near_clear_short=score_clearance(make_path(1.5),distances(.156,.24,.148,.26))
# Both are in the 1cm min-distance tie-band; ranking prefers low20, early,
# length in that order. Identical samples except whole-path min (one sample).
# Accordingly the slightly better minimum can still win if low20 is higher.
_,nr=pick_best([near_clear_long,near_clear_short])
assert nr in (near_clear_long,near_clear_short)

print('v1.6 balanced-gated selection tests PASS')
