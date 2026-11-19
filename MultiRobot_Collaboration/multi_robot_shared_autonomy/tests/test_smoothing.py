import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import coordination_utils as cu


def make_plan(data):
    return {'points':[{'time':float(t),'positions':[float(x) for x in q]} for t,q in data],
            'joint_names':['j1','j2'],'start':list(data[0][1]),'goal':list(data[-1][1])}


class SmoothTests(unittest.TestCase):
    def test_preserves_knots_endpoints_times(self):
        p=make_plan([(0,(0,0)),(1,(1,0)),(2,(2,.5)),(3,(3,.5))])
        o=cu.smooth_joint_plan(p)
        self.assertEqual(o['points'][0],p['points'][0])
        self.assertEqual(o['points'][-1],p['points'][-1])
        self.assertEqual(len(p['points']),4)
        for item in p['points']:
            hit=[q for q in o['points'] if abs(q['time']-item['time'])<1e-8]
            self.assertEqual(len(hit),1)
            for a,b in zip(hit[0]['positions'],item['positions']):self.assertAlmostEqual(a,b)
        self.assertTrue(all(a['time']<b['time'] for a,b in zip(o['points'],o['points'][1:])))

    def test_no_overshoot_at_reversal_and_hold(self):
        p=make_plan([(0,(0,0)),(1,(1,0)),(2,(-1,0)),(3,(-1,2)),(4,(-1,2))])
        o=cu.smooth_joint_plan(p)
        for a,b in zip(p['points'],p['points'][1:]):
            seg=[q for q in o['points'] if a['time']<=q['time']<=b['time']]
            for q in seg:
                for j in range(2):
                    self.assertGreaterEqual(q['positions'][j],min(a['positions'][j],b['positions'][j])-1e-8)
                    self.assertLessEqual(q['positions'][j],max(a['positions'][j],b['positions'][j])+1e-8)

    def test_reject_bad_time(self):
        with self.assertRaises(ValueError):
            cu.smooth_joint_plan(make_plan([(0,(0,0)),(1,(1,0)),(1,(2,0)),(2,(3,0))]))

    def test_no_inplace_change(self):
        p=make_plan([(0,(0,0)),(1,(1,0)),(2,(2,0))])
        old=[dict(x) for x in p['points']]
        cu.smooth_joint_plan(p)
        self.assertEqual(p['points'],old)

if __name__=='__main__':unittest.main()
