"""ROS-free bounded trajectory and JSON helper functions used by real driver bridge."""
import math

JOINTS = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')


def maxdiff(a,b):
    if set(a) != set(JOINTS) or set(b) != set(JOINTS):
        raise ValueError('Wrong joint dictionary keys')
    if not all(math.isfinite(float(a[n])) and math.isfinite(float(b[n])) for n in JOINTS):
        raise ValueError('Non-finite joint data')
    return max(abs(float(a[n])-float(b[n])) for n in JOINTS)


def segment_length(a,b):
    return sum(abs(float(a[n])-float(b[n])) for n in JOINTS)


def length(states):
    return sum(segment_length(a,b) for a,b in zip(states,states[1:]))


def path_fraction(states, q):
    """Approximate observed arc progress from nearest trajectory sample."""
    if len(states) < 2:
        raise ValueError('Missing path')
    distances = [segment_length(x,q) for x in states]
    idx = min(range(len(states)),key=lambda i:distances[i])
    total = length(states)
    if total <= 1e-8:
        raise ValueError('Degenerate path')
    progress = length(states[:idx+1]) / total
    return progress, distances[idx]


def sample_at_fraction(states, fraction):
    if not (0.0 <= fraction <= 1.0):
        raise ValueError('fraction outside [0,1]')
    total = length(states)
    if total <= 1e-8:
        raise ValueError('Degenerate path')
    target = fraction*total
    traveled=0.0
    for a,b in zip(states,states[1:]):
        delta=segment_length(a,b)
        if delta > 0 and traveled+delta >= target:
            ratio=(target-traveled)/delta
            return {n:float(a[n])+ratio*(float(b[n])-float(a[n])) for n in JOINTS}
        traveled+=delta
    return dict(states[-1])


def within_envelope(states,start,max_departure=0.18,max_path=0.55):
    if len(states) < 2:
        raise ValueError('At least two samples required')
    for s in states:
        if maxdiff(s,start) > max_departure:
            raise ValueError('Proposed trajectory departed guarded local joint region')
    if length(states) > max_path:
        raise ValueError('Proposed trajectory path length too high')
    return True
