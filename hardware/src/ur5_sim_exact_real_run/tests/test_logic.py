import importlib.util
from pathlib import Path
import unittest

p = Path(__file__).resolve().parents[1]/'ur5_sim_exact_real_run'/'logic.py'
spec=importlib.util.spec_from_file_location('ur5_logic_for_test',p)
logic=importlib.util.module_from_spec(spec)
spec.loader.exec_module(logic)

class TestPureLogic(unittest.TestCase):
    def test_path_progress(self):
        q0={n:0. for n in logic.JOINTS}
        q1=dict(q0); q1['wrist_1_joint']=1.
        q2=dict(q0); q2['wrist_1_joint']=2.
        f,d=logic.path_fraction([q0,q1,q2],q1)
        self.assertAlmostEqual(f,0.5)
        self.assertAlmostEqual(d,0.)
    def test_interpolate(self):
        a={n:0. for n in logic.JOINTS}
        b={n:0. for n in logic.JOINTS}; b['wrist_1_joint']=2.
        self.assertAlmostEqual(logic.sample_at_fraction([a,b],.22)['wrist_1_joint'],.44)
    def test_reject_departure(self):
        a={n:0. for n in logic.JOINTS}
        b=dict(a); b['wrist_1_joint']=5.
        with self.assertRaises(ValueError): logic.within_envelope([a,b],a)

if __name__=='__main__':unittest.main()
