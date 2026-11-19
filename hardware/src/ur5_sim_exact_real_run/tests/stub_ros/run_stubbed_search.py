"""Child process: run runner._replan_search against stub ROS + toy UR5.

Deterministic planner stub: replays replan_fixture.json seeds (collision-free
but 5.1-5.4 rad L1 vs. a 3.98 rad limit) interleaved with MoveIt failures.
The stub ActionClient raises on any attempt to send motion.
Prints one JSON line.  Usage: run_stubbed_search.py optimize|baseline
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PKG = HERE.parents[1]
sys.path[:0] = [str(HERE), str(PKG), str(PKG.parent / 'ur5_real_return_start')]

import rclpy  # noqa: E402  (stub)
from stubbag import Bag  # noqa: E402
import toy_ur5 as T  # noqa: E402
from ur5_sim_exact_real_run import runner, replan_optimization as ro  # noqa: E402
from ur5_sim_exact_real_run.logic import JOINTS  # noqa: E402

FIX = json.loads((HERE / 'replan_fixture.json').read_text())
assert 'stub' in rclpy.__file__ or 'stub_ros' in rclpy.__file__, 'real rclpy shadowed the stub'


class Backend:
    def __init__(self):
        self.box = None
        self.plans = 0

    @staticmethod
    def q(rs):
        d = dict(zip(rs.joint_state.name, rs.joint_state.position))
        return [d[n] for n in JOINTS]

    def call(self, client, req, timeout=12.0):
        name = client.srv_name
        if name == '/check_state_validity':
            return Bag(valid=T.valid(self.q(req.robot_state), self.box))
        if name == '/compute_fk':
            O = T.origins(self.q(req.robot_state))
            poses = [Bag(pose=Bag(position=Bag(x=O[T.LINK_ORIGIN[n]][0], y=O[T.LINK_ORIGIN[n]][1],
                                               z=O[T.LINK_ORIGIN[n]][2]))) for n in req.fk_link_names]
            return Bag(error_code=Bag(val=1), pose_stamped=poses, fk_link_names=list(req.fk_link_names))
        if name == '/get_planning_scene':
            return Bag(scene=Bag(world=Bag(collision_objects=[Bag(id=runner.VIRTUAL_BOX)] if self.box else [])))
        if name == '/apply_planning_scene':
            o = req.scene.world.collision_objects[0]
            if o.operation == 0:
                p = o.primitive_poses[0].position
                self.box = ([p.x, p.y, p.z], o.primitives[0].dimensions[0])
            else:
                self.box = None
            return Bag(success=True)
        if name == '/plan_kinematic_path':
            self.plans += 1
            if self.plans % 3 == 1:   # every third request: ValidateSolution-style failure
                return Bag(motion_plan_response=Bag(error_code=Bag(val=99999)))
            seed = FIX['seeds'][(self.plans // 3) % len(FIX['seeds'])]
            verts = [dict(zip(JOINTS, q)) for q in seed]
            jt = runner.JointTrajectory()
            jt.joint_names = list(JOINTS)
            for t, q, qd, qdd in ro.time_parameterize(verts, vmax=0.047, amax=0.15, dt=0.1):
                pt = runner.JointTrajectoryPoint()
                pt.positions = [q[n] for n in JOINTS]
                pt.velocities = [qd[n] for n in JOINTS]
                pt.accelerations = [qdd[n] for n in JOINTS]
                ns = int(round(t * 1e9))
                pt.time_from_start = Bag(sec=ns // 10**9, nanosec=ns % 10**9)
                jt.points.append(pt)
            return Bag(motion_plan_response=Bag(error_code=Bag(val=1), trajectory=Bag(joint_trajectory=jt)))
        raise AssertionError(f'unexpected service {name}')


def main():
    optimize = sys.argv[1] == 'optimize'
    ro.DEFAULT_PROTECT_FRACTIONS = (0.20, 0.10)   # keep the test fast
    rclpy.init()
    node = runner.OriginalSimRealRunner()
    be = Backend()
    node.call = be.call
    node.min_z = 0.0
    d = lambda v: dict(zip(JOINTS, v))
    stop, goal = d(FIX['stop']), d(FIX['goal'])
    blocker = dict(center_m=FIX['box']['center'], size_m=FIX['box']['size'],
                   link=FIX['box']['link'], lookahead_fraction=FIX['box']['fraction'])
    node.virtual_box(blocker['center_m'], blocker['size_m'])
    selected, report = node._replan_search(stop, goal, blocker, guard=lambda: None,
                                           optimize=optimize, max_attempts=8)
    out = dict(report={k: v for k, v in report.items() if k != 'attempts_log'}, final_ok=None)
    if selected is not None:
        states = node.validate_path(selected['trajectory'], stop, goal)
        node.check_upper_path(states, 'FINAL')
        runner.check_return_trajectory_timing(selected['trajectory'])
        dense_ok = all(T.valid([s[n] for n in JOINTS], be.box) for s in states)
        out.update(final_ok=dense_ok, optimized=selected['optimized'], length=selected['length'],
                   direct=report['direct_l1'], vertices=selected.get('vertices'))
    json.dumps(report)  # whole report must be JSON-serializable
    print('RESULT ' + json.dumps(out))


if __name__ == '__main__':
    main()
