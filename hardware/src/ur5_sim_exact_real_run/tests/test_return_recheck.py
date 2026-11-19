"""ROS-free regression: stage-specific path envelope on live execution recheck."""
import ast
import inspect
from pathlib import Path
import textwrap
import unittest

SOURCE = Path(__file__).resolve().parents[1] / 'ur5_sim_exact_real_run' / 'runner.py'


def load_recheck():
    src = SOURCE.read_text()
    tree = ast.parse(src)
    klass = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                 and n.name == 'OriginalSimRealRunner')
    node = next(n for n in klass.body if isinstance(n, ast.FunctionDef)
                and n.name == '_recheck')
    mod = ast.fix_missing_locations(ast.Module(body=[node], type_ignores=[]))
    env = {
        'LIVE_DRIFT': .010,
        'maxdiff': lambda a,b: abs(a-b),
        'check_return_trajectory_timing': lambda t: None,
    }
    exec(compile(mod, str(SOURCE), 'exec'), env)
    return env['_recheck']


class Dummy:
    return_route_preview = False

    def __init__(self):
        self.seen = []
        self.force_failure = False

    def require_real_robot(self):
        return None

    def require_operational(self, stable):
        assert stable is True

    def actual_joints(self):
        return 0

    def validate_path(self,traj,start,goal):
        self.seen.append(self.return_route_preview)
        if self.force_failure:
            raise RuntimeError('synthetic collision rejection')
        # Mimic the stage-specific envelope for 8 joint-rad path:
        limit = 12.0 if self.return_route_preview else 6.5
        if traj > limit:
            raise ValueError('Proposed trajectory path length too high')


class ReturnRecheckTests(unittest.TestCase):
    def test_return_recheck_accepts_path_under_return_limit(self):
        d=Dummy()
        load_recheck()(d, 8., 0, 1, return_route=True)
        self.assertEqual(d.seen, [True])
        self.assertFalse(d.return_route_preview)

    def test_goal_recheck_keeps_strict_limit(self):
        d=Dummy()
        with self.assertRaisesRegex(ValueError,'path length too high'):
            load_recheck()(d,8.,0,1)
        self.assertEqual(d.seen,[False])
        self.assertFalse(d.return_route_preview)

    def test_restores_route_flag_on_failure(self):
        d=Dummy()
        d.force_failure=True
        with self.assertRaisesRegex(RuntimeError,'collision'):
            load_recheck()(d,8.,0,1,return_route=True)
        self.assertFalse(d.return_route_preview)


if __name__=='__main__':
    unittest.main()
