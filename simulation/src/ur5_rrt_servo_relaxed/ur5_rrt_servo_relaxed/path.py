"""Deterministic joint-space path following helpers (no ROS imports)."""
import bisect
import math


def distance(a, b):
    return math.sqrt(sum((x-y)**2 for x, y in zip(a, b)))


class JointPath:
    """Project measured joints onto RRT-Connect's piecewise-linear path.

    The MoveIt result supplies a collision-checked geometric path. Servo
    accepts low-speed JointJog velocity requests that track a lookahead point
    on this path. This tracker is not a certified trajectory controller.
    """
    def __init__(self, points, names, robot_names):
        if len(points) < 2 or set(names) != set(robot_names) or len(names) != len(robot_names):
            raise ValueError('Invalid RRT-Connect trajectory or joint names')
        self.robot_names = tuple(robot_names)
        self.points = [tuple(float(p[names.index(n)]) for n in robot_names) for p in points]
        self.cumulative = [0.0]
        for a, b in zip(self.points[:-1], self.points[1:]):
            self.cumulative.append(self.cumulative[-1] + distance(a,b))
        self.length = self.cumulative[-1]
        if self.length < 0.15:
            raise ValueError('Planned path too short to run obstacle demo')

    def at(self, arc):
        s = max(0.0, min(float(arc), self.length))
        i = min(len(self.points)-2, max(0, bisect.bisect_right(self.cumulative, s)-1))
        seg = self.cumulative[i+1] - self.cumulative[i]
        alpha = min(1.0, max(0.0, (s-self.cumulative[i])/max(seg, 1e-12)))
        a, b = self.points[i], self.points[i+1]
        return tuple((1-alpha)*x + alpha*y for x,y in zip(a,b))

    def closest(self, q, min_arc=0.0):
        """Find closest position on path, never jumping too far backwards."""
        q = tuple(q)
        best = (float('inf'), max(0.0, min_arc))
        for i, (a,b) in enumerate(zip(self.points[:-1],self.points[1:])):
            lo, hi = self.cumulative[i:i+2]
            if hi < min_arc:
                continue
            d = [y-x for x,y in zip(a,b)]
            l2 = sum(v*v for v in d)
            t = max(0.0,min(1.0,sum((x-y)*v for x,y,v in zip(q,a,d))/max(l2,1e-12)))
            t = max(t,(min_arc-lo)/max(hi-lo,1e-12))
            if t > 1.0:
                continue
            projection = tuple(x+t*v for x,v in zip(a,d))
            err = sum((x-y)**2 for x,y in zip(q,projection))
            if err < best[0]:
                best = err, lo+t*(hi-lo)
        return max(0.0,min(self.length,best[1]))

    def command(self, q, progress_arc, lookahead=0.08, gain=1.5, speed_cap=0.11):
        target = self.at(min(self.length, progress_arc+lookahead))
        err = [b-a for a,b in zip(q,target)]
        vel = [max(-speed_cap, min(speed_cap, gain*e)) for e in err]
        return vel

    def max_goal_error(self, q):
        return max(abs(x-y) for x,y in zip(q, self.points[-1]))
