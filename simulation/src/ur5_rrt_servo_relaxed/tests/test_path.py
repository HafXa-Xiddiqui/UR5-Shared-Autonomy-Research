from ur5_rrt_servo_relaxed.path import JointPath

J = ('a','b','c')
P = JointPath([(0,0,0),(.1,0,0),(.5,0,0),(.5,.5,0)], J, J)
assert abs(P.length-1)<1e-10
assert abs(P.at(.3)[0]-.3)<1e-10
assert abs(P.closest((.4,.2,0))-.7)<1e-10
assert P.command((0,0,0),0)[0] > 0
assert P.command((0,0,0),0)[0] <= .12
assert P.max_goal_error((.5,.5,0)) == 0
assert P.closest((.1,0,0), .4) >= .4
try:
    JointPath([(0,0,0)], J,J)
    raise AssertionError('Must reject 1-point plan')
except ValueError:
    pass
print('JointPath offline tests PASS')
