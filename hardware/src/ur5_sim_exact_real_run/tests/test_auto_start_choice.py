"""ROS-free regression tests for hardware-only auto-start selection."""
import ast
from pathlib import Path
import unittest

SOURCE = Path(__file__).resolve().parents[1] / 'ur5_sim_exact_real_run' / 'scenario.py'


def load_choose():
    tree = ast.parse(SOURCE.read_text())
    klass = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'RealReactive')
    node = next(n for n in klass.body if isinstance(n, ast.FunctionDef) and n.name == 'choose_original_start')
    code = ast.fix_missing_locations(ast.Module(body=[node], type_ignores=[]))
    joints = ('shoulder_pan_joint','shoulder_lift_joint','elbow_joint',
              'wrist_1_joint','wrist_2_joint','wrist_3_joint')
    def maxdiff(a, b):
        return max(abs(a[n]-b[n]) for n in joints)
    env = {'JOINTS': joints, 'maxdiff': maxdiff}
    exec(compile(code, str(SOURCE), 'exec'), env)
    return env['choose_original_start'], joints


class Logger:
    def info(self, _): pass
    def warn(self, _): pass


class Dummy:
    def __init__(self, current, valid=None):
        self.current = current
        self.valid = valid or {'bent-sim', 'real-snapshot'}
    def actual_joints(self): return self.current
    def is_valid(self, pose):
        return self._name(pose) in self.valid
    def in_original_upper_workspace(self, pose, margin):
        return self._name(pose) in self.valid
    @staticmethod
    def _name(pose):
        return 'bent-sim' if abs(pose['shoulder_pan_joint']) < 0.05 else 'real-snapshot'
    def get_logger(self): return Logger()


class AutoStartTests(unittest.TestCase):
    def test_auto_chooses_nearest_valid_original_preset(self):
        choose, joints = load_choose()
        current = dict(zip(joints,(-1.47,-.51,-.80,-.08,-1.38,1.23)))
        selected, _ = choose(Dummy(current), 'auto')
        self.assertEqual(selected, 'real-snapshot')

    def test_explicit_bent_sim_is_unaffected(self):
        choose, joints = load_choose()
        current = dict(zip(joints,(-1.47,-.51,-.80,-.08,-1.38,1.23)))
        selected, _ = choose(Dummy(current), 'bent-sim')
        self.assertEqual(selected, 'bent-sim')

    def test_auto_falls_back_when_nearest_invalid(self):
        choose, joints = load_choose()
        current = dict(zip(joints,(-1.47,-.51,-.80,-.08,-1.38,1.23)))
        selected, _ = choose(Dummy(current, valid={'bent-sim'}), 'auto')
        self.assertEqual(selected, 'bent-sim')


if __name__ == '__main__':
    unittest.main()
