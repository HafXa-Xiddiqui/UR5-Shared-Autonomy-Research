"""Runs runner._replan_search end-to-end WITHOUT ROS (stub modules + toy UR5).

A subprocess keeps the stub rclpy/moveit modules away from any real ROS
installation on sys.path.  Fixture seeds are collision-free MoveIt-like paths
of 5.1-5.4 rad L1 while the limit is 3 x 1.33 = 3.98 rad, i.e. the reported
hardware failure regime.  Nothing here validates real geometry or hardware.
"""
import json
import subprocess
import sys
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent / 'stub_ros' / 'run_stubbed_search.py'


def run(mode):
    proc = subprocess.run([sys.executable, '-s', str(SCRIPT), mode], capture_output=True,
                          text=True, timeout=600, env={'PYTHONHASHSEED': '0', 'PATH': ''})
    line = [l for l in proc.stdout.splitlines() if l.startswith('RESULT ')]
    if proc.returncode != 0 or not line:
        raise AssertionError(f'stubbed search failed ({proc.returncode}):\n{proc.stdout[-3000:]}\n{proc.stderr[-3000:]}')
    return json.loads(line[-1][7:]), proc.stdout


class StubbedReplanSearch(unittest.TestCase):
    def test_baseline_reproduces_failure(self):
        out, log = run('baseline')
        tally = out['report']['tally']
        self.assertNotIn('selected', out['report'])
        self.assertGreater(tally.get('raw:planner', 0), 0)
        self.assertGreater(tally.get('raw:length_ratio', 0), 0)
        self.assertEqual(tally.get('raw:eligible', 0), 0)

    def test_optimized_finds_short_validated_path(self):
        out, log = run('optimize')
        self.assertIn('selected', out['report'], log[-3000:])
        self.assertTrue(out['optimized'])
        self.assertTrue(out['final_ok'])
        self.assertLessEqual(out['length'], 3.0 * out['direct'] + 1e-9)
        self.assertLessEqual(out['length'], 6.5)
        self.assertGreater(out['report']['tally'].get('raw:length_ratio', 0), 0)
        self.assertNotIn('MOTION SENT', log)


if __name__ == '__main__':
    unittest.main()
