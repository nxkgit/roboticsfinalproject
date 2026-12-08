#!/usr/bin/env python3
# Unit tests for arm_geometry.py (no ROS needed):
#   cd arm && python3 -m unittest -v test_arm_geometry
import math
import os
import random
import unittest

import numpy as np

import arm_geometry as ag

SHAPES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'shapes')


class TestKinematics(unittest.TestCase):
    def test_up_pose_matches_moveit(self):
        # MoveIt sim, all joints 0: arm_link5 at (0.0961, 0, 0.55885), identity orientation
        T = ag.fk([0, 0, 0, 0, 0])
        np.testing.assert_allclose(T[:3, 3], [0.0961, 0.0, 0.55885], atol=1e-4)
        np.testing.assert_allclose(T[:3, :3], np.eye(3), atol=1e-3)

    def test_pen_elevation(self):
        self.assertAlmostEqual(ag.pen_elevation([0, 0, 0, 0, 0]), math.pi / 2)
        _, axis = ag.tip([0, -0.8, -0.8, 0.03, 0])          # pitch sum -pi/2: forward
        self.assertGreater(axis[0], 0.999)
        _, axis = ag.tip([0, -0.6, -1.0, -1.5416, 0])       # pitch sum -pi: down
        self.assertLess(axis[2], -0.999)

    def test_ik_round_trip(self):
        random.seed(3)
        for _ in range(2000):
            q = [random.uniform(-1.5, 1.5) for _ in range(4)] + [0.0]
            p, _ = ag.tip(q, 0.03)
            r = ag.ik(p, ag.pen_elevation(q), q, 0.03)
            self.assertTrue(r.ok, (q, r.reason))
            np.testing.assert_allclose(ag.tip(r.q, 0.03)[0], p, atol=2e-4)
            self.assertAlmostEqual(ag.pen_elevation(r.q), ag.pen_elevation(q), places=6)

    def test_ik_refuses_out_of_reach(self):
        r = ag.ik([0.8, 0, 0.3], 0.0, ag.nominal_seed('wall'))
        self.assertFalse(r.ok)
        self.assertIn('out of reach', r.reason)

    def test_ik_keeps_branch_near_seed(self):
        a = ag.ik([0.42, 0.0, 0.23], 0.0, ag.nominal_seed('wall'))
        b = ag.ik([0.42, 0.002, 0.23], 0.0, a.q)
        self.assertTrue(a.ok and b.ok)
        self.assertLess(max(abs(x - y) for x, y in zip(a.q, b.q)), 0.05)


class TestPlanning(unittest.TestCase):
    def test_surface_round_trip(self):
        for plane, c, s in (('wall', (0.01, 0.23), 0.42), ('table', (0.24, -0.02), 0.04)):
            p = ag.surface_to_base(0.01, -0.02, plane, c, s)
            u, v, h = ag.base_to_surface(p, plane, c, s)
            self.assertAlmostEqual(u, 0.01)
            self.assertAlmostEqual(v, -0.02)
            self.assertAlmostEqual(h, 0.0)

    def test_shape_points_size_and_spacing(self):
        pts = ag.shape_points(ag.sg.load_shape('square', SHAPES_DIR), 0.06, 0.002)
        us, vs = [p[0] for p in pts], [p[1] for p in pts]
        self.assertAlmostEqual(max(us) - min(us), 0.06, places=6)
        self.assertAlmostEqual((max(us) + min(us)) / 2, 0.0, places=6)
        gaps = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
        self.assertLessEqual(max(gaps), 0.002 + 1e-9)

    def test_every_shape_plans_with_defaults(self):
        names = sorted(f[:-5] for f in os.listdir(SHAPES_DIR) if f.endswith('.yaml'))
        for plane in ag.PLANES:
            for n in names:
                pl = ag.plan_drawing(ag.sg.load_shape(n, SHAPES_DIR), plane, ag.DEFAULTS[plane]['size'])
                self.assertTrue(pl.ok, (plane, n, pl.reason))
                for p, t in zip(pl.points, pl.tips):     # every IK solution lands on its point
                    np.testing.assert_allclose(t, p, atol=2e-4)
                self.assertTrue(all(b > a for a, b in zip(pl.times, pl.times[1:])))

    def test_pen_up_down_sequence(self):
        pl = ag.plan_drawing(ag.sg.load_shape('square', SHAPES_DIR), 'wall', 0.04, lift=0.02)
        self.assertFalse(pl.pen_down[0])
        self.assertFalse(pl.pen_down[-1])
        downs = [i for i, d in enumerate(pl.pen_down) if d]
        self.assertEqual(downs, list(range(downs[0], downs[-1] + 1)))   # one continuous stroke
        u, v, h = ag.base_to_surface(pl.points[0], 'wall', ag.DEFAULTS['wall']['center'], 0.42)
        self.assertAlmostEqual(h, 0.02)                                 # hovers lift off the sheet
        for i in downs:
            self.assertAlmostEqual(ag.base_to_surface(pl.points[i], 'wall', ag.DEFAULTS['wall']['center'],
                                                      0.42)[2], 0.0)

    def test_speed_limits_respected(self):
        pl = ag.plan_drawing(ag.sg.load_shape('circle', SHAPES_DIR), 'wall', 0.06, speed=0.02, joint_speed=0.3)
        for i in range(1, len(pl.points)):
            dt = pl.times[i] - pl.times[i - 1]
            self.assertLessEqual(np.linalg.norm(pl.points[i] - pl.points[i - 1]) / dt, 0.02 + 1e-9)
            self.assertLessEqual(max(abs(a - b) for a, b in zip(pl.joints[i], pl.joints[i - 1])) / dt,
                                 0.3 + 1e-9)

    def test_too_big_is_refused(self):
        pl = ag.plan_drawing(ag.sg.load_shape('square', SHAPES_DIR), 'wall', 0.30)
        self.assertFalse(pl.ok)
        self.assertIn('out of reach', pl.reason)

    def test_scan_finds_default_region(self):
        side, c, n = ag.scan_workspace('wall', 0.42, res=0.01)
        self.assertGreaterEqual(side, ag.DEFAULTS['wall']['size'])
        self.assertGreater(n, 0)


if __name__ == '__main__':
    unittest.main()
