"""Pure-Python approximate UR5 (standard DH, capsule links, one box) for tests.

NOT the real robot geometry; only a deterministic stand-in so the runner's
search/optimization code can be exercised without ROS or MoveIt."""
import math

D = (0.089159, 0, 0, 0.10915, 0.09465, 0.0823)
A = (0, -0.425, -0.39225, 0, 0, 0)
AL = (math.pi / 2, 0, 0, math.pi / 2, -math.pi / 2, 0)
RADII = (0.075, 0.06, 0.05, 0.045, 0.045, 0.04)
STEPS = (4, 16, 15, 4, 4, 4)
LINK_ORIGIN = {'tool0': 6, 'wrist_3_link': 5, 'wrist_2_link': 4, 'forearm_link': 2}


def origins(q):
    T = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]]
    out = [(0., 0., 0.)]
    for i in range(6):
        ct, st, ca, sa = math.cos(q[i]), math.sin(q[i]), math.cos(AL[i]), math.sin(AL[i])
        Ti = ((ct, -st * ca, st * sa, A[i] * ct), (st, ct * ca, -ct * sa, A[i] * st), (0., sa, ca, D[i]))
        T = [[sum(T[r][k] * Ti[k][c] for k in range(3)) + (T[r][3] if c == 3 else 0.)
              for c in range(4)] for r in range(3)]
        out.append((T[0][3], T[1][3], T[2][3]))
    return out


def box_distance(p, center, size):
    h = size / 2.0
    return math.sqrt(sum(max(abs(p[k] - center[k]) - h, 0.) ** 2 for k in range(3)))


def valid(q, box):
    if box is None:
        return True
    center, size = box
    O = origins(q)
    for i in range(6):
        a, b, n = O[i], O[i + 1], STEPS[i]
        for j in range(n + 1):
            t = j / n
            p = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]))
            if box_distance(p, center, size) < RADII[i]:
                return False
    return True
