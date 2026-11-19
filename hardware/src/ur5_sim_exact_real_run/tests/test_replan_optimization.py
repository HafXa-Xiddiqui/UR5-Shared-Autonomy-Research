"""ROS-free tests for replan_optimization (geometry proposals + time law).

The unchanged ur5_real_return_start timing checker is extracted by AST (it
lives in a module that imports rclpy) and applied to the time-law output.
"""
import ast
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
from ur5_sim_exact_real_run import replan_optimization as ro  # noqa: E402
from ur5_sim_exact_real_run.logic import JOINTS, length  # noqa: E402

RETURN_MAIN = PKG.parent / 'ur5_real_return_start' / 'ur5_real_return_start' / 'main.py'


def q(*v):
    v = list(v) + [0.0] * (6 - len(v))
    return dict(zip(JOINTS, map(float, v)))


def load_timing_checker():
    tree = ast.parse(RETURN_MAIN.read_text())
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
              and n.name == 'check_return_trajectory_timing')
    consts = [n for n in tree.body if isinstance(n, ast.Assign)
              and isinstance(n.targets[0], ast.Name) and n.targets[0].id.startswith('RETURN_')
              or (isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
                  and n.targets[0].id in ('MIN_RETURN_DURATION', 'MAX_RETURN_DURATION'))]
    env = {'math': math, 'JOINTS': JOINTS}
    exec(compile(ast.fix_missing_locations(ast.Module(body=consts + [fn], type_ignores=[])),
                 str(RETURN_MAIN), 'exec'), env)
    return env['check_return_trajectory_timing']


def as_traj(samples):
    pts = []
    for t, pos, vel, acc in samples:
        ns = int(round(t * 1e9))
        pts.append(SimpleNamespace(
            positions=[pos[n] for n in JOINTS], velocities=[vel[n] for n in JOINTS],
            accelerations=[acc[n] for n in JOINTS],
            time_from_start=SimpleNamespace(sec=ns // 10**9, nanosec=ns % 10**9)))
    return SimpleNamespace(joint_names=list(JOINTS), points=pts)


# Toy joint-space world: forbidden box in (j0, j1); everything else valid.
OBST = ((0.4, 0.6), (-0.3, 0.3))


def toy_valid(s):
    return not (OBST[0][0] <= s[JOINTS[0]] <= OBST[0][1] and OBST[1][0] <= s[JOINTS[1]] <= OBST[1][1])


def toy_clearance(s):
    dx = max(OBST[0][0] - s[JOINTS[0]], 0, s[JOINTS[0]] - OBST[0][1])
    dy = max(OBST[1][0] - s[JOINTS[1]], 0, s[JOINTS[1]] - OBST[1][1])
    return math.hypot(dx, dy)


def densify(vertices, step=0.008):
    out = []
    for a, b in zip(vertices, vertices[1:]):
        n = max(1, math.ceil(ro.linf(a, b) / step))
        out += [ro.lerp(a, b, k / n) for k in range(n)]
    return out + [vertices[-1]]


def dense_valid(vertices, step=0.002):
    return all(toy_valid(s) for s in densify(vertices, step))


# A long but valid detour (goes far around the obstacle, wiggles joint 3).
DETOUR = [q(0, 0), q(0.1, 0.6, 0, 0.5), q(0.3, 1.2, 0, 1.0), q(0.9, 1.0, 0, 0.6),
          q(1.2, 0.4, 0, 0.2), q(1.0, 0.0)]


class GeometryTests(unittest.TestCase):
    def test_detour_fixture_is_valid(self):
        self.assertTrue(dense_valid(DETOUR))
        self.assertFalse(dense_valid([q(0, 0), q(1.0, 0)]))

    def test_coarse_to_fine_covers_once(self):
        for n in (1, 2, 3, 7, 64, 100):
            order = ro.coarse_to_fine(n)
            self.assertEqual(sorted(order), list(range(n + 1)))
            self.assertEqual(order[:2], [0, n])

    def test_checker_rejects_crossing_and_budget(self):
        chk = ro.SegmentChecker(toy_valid)
        self.assertFalse(chk(q(0, 0), q(1, 0)))
        self.assertTrue(chk(q(0, 0.5), q(1, 0.5)))
        with self.assertRaises(ro.OptimizationBudgetExceeded):
            ro.SegmentChecker(toy_valid, call_budget=3)(q(0, 0.5), q(1, 0.5))
        with self.assertRaises(ValueError):
            ro.SegmentChecker(toy_valid, fine_step=0.01)

    def test_checker_clearance_floor(self):
        chk = ro.SegmentChecker(toy_valid, toy_clearance, clearance_floor=0.25)
        self.assertFalse(chk(q(0, 0.5), q(1, 0.5)))   # 0.2 from obstacle
        self.assertTrue(chk(q(0, 0.6), q(1, 0.6)))

    def test_reduce_vertices_bounded_and_valid(self):
        dense = densify(DETOUR)
        chk = ro.SegmentChecker(toy_valid)
        red = ro.reduce_vertices(dense, chk, tol=0.01)
        self.assertLess(len(red), len(dense) / 10)
        self.assertEqual(red[0], dense[0])
        self.assertEqual(red[-1], dense[-1])
        self.assertTrue(dense_valid(red))
        # Reduction may only remove (near-)collinear detail: length within 1%.
        self.assertAlmostEqual(length(red), length(dense), delta=0.01 * length(dense))

    def test_optimize_shortens_and_stays_valid(self):
        dense = densify(DETOUR)
        for pf in ro.DEFAULT_PROTECT_FRACTIONS:
            chk = ro.SegmentChecker(toy_valid)
            out = ro.optimize_polyline(dense, chk, protect_fraction=pf)
            self.assertTrue(dense_valid(out), pf)
            self.assertLess(length(out), 0.75 * length(dense), pf)
            self.assertLessEqual(len(out), 12)
            self.assertLess(ro.linf(out[0], dense[0]), 1e-12)
            self.assertLess(ro.linf(out[-1], dense[-1]), 1e-12)

    def test_protected_prefix_is_kept(self):
        dense = densify(DETOUR)
        red = ro.reduce_vertices(dense, ro.SegmentChecker(toy_valid))
        out = ro.optimize_polyline(dense, ro.SegmentChecker(toy_valid), protect_fraction=0.3)
        cut = 0.3 * length(red)
        pre_red, _ = ro.split_at_arc(red, cut)
        pre_out, _ = ro.split_at_arc(out, cut)
        for a, b in zip(pre_red, pre_out):
            self.assertLess(ro.linf(a, b), 1e-9)

    def test_optimizer_respects_clearance_floor(self):
        dense = densify(DETOUR)
        chk = ro.SegmentChecker(toy_valid, toy_clearance, clearance_floor=0.15)
        out = ro.optimize_polyline(dense, chk, protect_fraction=0.2)
        # Vertex reduction may shift the path by <= 0.01 rad before the floor
        # applies to new chords; prefix samples come from the input path.
        self.assertGreaterEqual(min(toy_clearance(s) for s in densify(out, 0.004)), 0.15 - 0.011)

    def test_thin_sliver_in_seed_is_never_passed_through(self):
        # A 0.002-rad slab the 0.008-rad seed sampling steps over.
        def sliver_valid(s):
            return toy_valid(s) and not (1.1003 <= s[JOINTS[0]] <= 1.1023 and s[JOINTS[1]] > 0.3)
        seed = densify(DETOUR, 0.008)
        self.assertTrue(all(sliver_valid(s) for s in seed))          # sampled check passes
        self.assertFalse(all(sliver_valid(s) for s in densify(DETOUR, 0.0005)))
        for pf in (0.2, 0.9 - 1e-9):
            try:
                out = ro.optimize_polyline(seed, ro.SegmentChecker(sliver_valid), protect_fraction=pf)
            except ro.InputPathInvalid:
                continue
            self.assertTrue(all(sliver_valid(s) for s in densify(out, 0.0005)), pf)

    def test_verify_polyline(self):
        chk = ro.SegmentChecker(toy_valid)
        self.assertTrue(chk(q(0, 0.5), q(1, 0.5)))
        self.assertTrue(chk.covered(q(0.2, 0.5), q(0.7, 0.5)))
        self.assertFalse(chk.covered(q(0.2, 0.5), q(0.7, 0.6)))
        ro.verify_polyline([q(0, 0.5), q(0.4, 0.5), q(1, 0.5)], chk)
        with self.assertRaises(ro.InputPathInvalid):
            ro.verify_polyline([q(0, 0.5), q(0.5, 0.0), q(1, 0.5)], chk)

    def test_merge_collinear_never_merges_a_curve(self):
        # 200 vertices on a quarter circle: every triple is nearly collinear,
        # but the chain as a whole is not.  Regression for a drift bug.
        arc = [q(math.cos(k * math.pi / 400), math.sin(k * math.pi / 400)) for k in range(201)]
        merged = ro.merge_collinear(arc)
        self.assertEqual(len(merged), len(arc))
        line = [q(0.01 * k, 0.02 * k) for k in range(50)] + [q(0.49, 1.5)]
        self.assertEqual(len(ro.merge_collinear(line)), 3)

    def test_excursion_breakdown_sums(self):
        dense = densify(DETOUR)
        exc = ro.excursion_breakdown(dense, dense[0], dense[-1])
        direct = sum(abs(dense[-1][n] - dense[0][n]) for n in JOINTS)
        self.assertAlmostEqual(sum(exc.values()), length(dense) - direct, places=9)
        self.assertGreater(exc[JOINTS[3]], 1.9)  # joint 3 goes 0 -> 1.0 -> 0


class TimeLawTests(unittest.TestCase):
    def test_limits_and_vertex_stops(self):
        verts = [q(0, 0), q(0.5, 0.2, -0.1), q(0.5, 0.21, -0.1), q(1.3, -0.4, 0.2, 0.3)]
        s = ro.time_parameterize(verts)
        times = [x[0] for x in s]
        self.assertTrue(all(b - a > 1e-3 for a, b in zip(times, times[1:])))
        for _, _, v, a in s:
            self.assertLessEqual(max(abs(x) for x in v.values()), ro.TIME_LAW_VMAX + 1e-9)
            self.assertLessEqual(max(abs(x) for x in a.values()), ro.TIME_LAW_AMAX + 1e-9)
        for (t0, p0, _, _), (t1, p1, _, _) in zip(s, s[1:]):
            self.assertLessEqual(ro.linf(p0, p1) / (t1 - t0), ro.TIME_LAW_VMAX + 1e-9)
        for vert in verts:
            hit = [x for x in s if ro.linf(x[1], vert) < 1e-12]
            self.assertTrue(hit)
            self.assertLess(max(abs(v) for v in hit[-1][2].values()), 1e-12)
        self.assertAlmostEqual(times[-1], ro.estimate_duration(verts), places=6)

    def test_positions_stay_on_polyline(self):
        verts = [q(0, 0), q(0.6, 0.3), q(0.2, 0.9, 0.4)]
        for _, p, _, _ in ro.time_parameterize(verts):
            d = min(self._dist_to_seg(p, a, b) for a, b in zip(verts, verts[1:]))
            self.assertLess(d, 1e-9)

    @staticmethod
    def _dist_to_seg(p, a, b):
        ab = [b[n] - a[n] for n in JOINTS]
        ap = [p[n] - a[n] for n in JOINTS]
        den = sum(x * x for x in ab)
        t = max(0, min(1, sum(x * y for x, y in zip(ap, ab)) / den)) if den else 0
        return max(abs(ap[i] - t * ab[i]) for i in range(6))

    def test_passes_unchanged_hardware_timing_checker(self):
        check = load_timing_checker()
        verts = [q(0, -1.2, 1.1, -1.5, -1.2), q(0.3, -0.9, 1.3, -1.4, -0.9),
                 q(0.62, -1.33, 1.41, -1.44, -0.99)]
        duration, vmax, amax, chord = check(as_traj(ro.time_parameterize(verts)))
        self.assertGreater(duration, 6.0)
        self.assertLessEqual(chord, 0.03)

    def test_short_triangular_segment(self):
        s = ro.time_parameterize([q(0), q(0.002)])
        self.assertAlmostEqual(s[-1][1][JOINTS[0]], 0.002)
        self.assertLessEqual(max(abs(x[2][JOINTS[0]]) for x in s), ro.TIME_LAW_VMAX)


class GateTests(unittest.TestCase):
    def test_proxy_gates(self):
        prox = [0.04 + 0.001 * k for k in range(41)]
        m = ro.proxy_metrics(prox)
        self.assertAlmostEqual(m['early_gain'], 0.008)
        self.assertEqual(ro.proxy_gate_reasons(m, min_start=.035, min_early=.025, min_path=.05,
                                               min_gain=.005, max_dip=.0075), ['fk_path_min'])

    def test_length_gates(self):
        r = ro.length_gate_reasons(5.65, 1.32, 60.8, max_abs=6.5, max_ratio=3.0, max_duration=120)
        self.assertEqual(r, ['length_ratio'])

    def test_proxy_floor(self):
        self.assertAlmostEqual(ro.optimized_proxy_floor(0.30, 0.05), 0.12)
        self.assertAlmostEqual(ro.optimized_proxy_floor(0.30, 0.05, cap=None), 0.195)
        self.assertAlmostEqual(ro.optimized_proxy_floor(0.06, 0.05), 0.06)
        self.assertAlmostEqual(ro.optimized_proxy_floor(0.10, 0.05), 0.07)

    def test_rank_cost_matches_v2(self):
        c = ro.rank_cost(3.02, 3.02, 0.074, 0.2, 0.12, 0.05)
        self.assertAlmostEqual(c, .65 + .27 * (0.046 / 0.07) + .08 * 0.2)


if __name__ == '__main__':
    unittest.main()
