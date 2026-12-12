#!/usr/bin/env python3
# Unit tests for dot_plan.py (no ROS needed).
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dot_plan as dp  # noqa: E402
import shape_geometry as sg  # noqa: E402

SHAPES = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'shapes')
AHEAD = 0.29


def square():
    return sg.load_shape('square', SHAPES)


class TestSquare(unittest.TestCase):
    def setUp(self):
        self.p = dp.plan_dots(square(), 0.40, 0.10, AHEAD)

    def test_dot_count(self):
        # side 1: 5 dots (both corners); sides 2, 3: 4 each; side 4: 3 (last would repeat the first)
        self.assertEqual(len(self.p.dots), 16)
        self.assertTrue(self.p.closed)
        self.assertEqual([sum(1 for d in self.p.dots if d.side == k) for k in range(4)], [5, 4, 4, 3])

    def test_dots_lie_on_the_square_and_are_spaced(self):
        d = self.p.dots
        # the plan frame puts the first dot dot_ahead in front of the robot; sides are 0.40 m
        self.assertAlmostEqual(d[0].x, AHEAD, places=6)
        self.assertAlmostEqual(d[0].y, 0.0, places=6)
        self.assertAlmostEqual(d[4].x, AHEAD + 0.40, places=6)      # corner 1
        self.assertAlmostEqual(d[8].y, 0.40, places=6)              # corner 2
        for a, b in zip(d, d[1:]):
            self.assertAlmostEqual(math.hypot(b.x - a.x, b.y - a.y), 0.10, places=6)

    def test_headings_turn_left_90_at_each_corner(self):
        hs = [d.heading for d in self.p.dots]
        self.assertAlmostEqual(hs[0], 0.0)
        self.assertAlmostEqual(hs[4], 0.0)                          # corner dot keeps the arriving heading
        self.assertAlmostEqual(hs[5], math.pi / 2)
        self.assertAlmostEqual(abs(hs[9]), math.pi)
        self.assertAlmostEqual(hs[13], -math.pi / 2)

    def test_first_pose_is_the_start_pose(self):
        p0 = self.p.poses[0]
        self.assertAlmostEqual(p0.x, 0.0)
        self.assertAlmostEqual(p0.y, 0.0)
        self.assertAlmostEqual(p0.yaw, 0.0)

    def test_every_pose_puts_the_dot_spot_on_its_dot(self):
        for d, pose in zip(self.p.dots, self.p.poses):
            x, y = dp.dot_world(pose, AHEAD)
            self.assertAlmostEqual(x, d.x, places=9)
            self.assertAlmostEqual(y, d.y, places=9)

    def test_moves_include_three_in_place_turns_plus_the_close(self):
        moves = dp.path_moves(self.p.poses)
        turns = [m for m in moves if abs(m[0]) > 0.1]
        self.assertEqual(len(turns), 3)                             # first heading is 0: no turn at the start
        for t, _ in turns:
            self.assertAlmostEqual(abs(t), math.pi / 2, places=6)
        self.assertEqual(len(moves), 16)

    def test_robot_translations_never_exceed_spacing_except_after_a_corner(self):
        for turn, dist in dp.path_moves(self.p.poses)[1:]:
            self.assertLessEqual(dist, math.hypot(0.10, AHEAD * 1.5) + 1e-6)

    def test_boxes(self):
        b = dp.dot_box(self.p.dots)
        self.assertAlmostEqual(b[2] - b[0], 0.40, places=6)
        self.assertAlmostEqual(b[3] - b[1], 0.40, places=6)
        f = dp.footprint_box(self.p.poses, 0.15)
        self.assertGreater(f[2] - f[0], 0.40)

    def test_time_estimate_is_positive_and_grows_with_dot_time(self):
        self.assertAlmostEqual(dp.dot_seconds(0.015, 1.0, 0.02, 0.5), 0.032 / 0.02 + 0.5 + 1.0)
        a = dp.estimate_seconds(self.p.poses, 0.1, 0.5, 5.0)
        b = dp.estimate_seconds(self.p.poses, 0.1, 0.5, 10.0)
        self.assertGreater(a, 0)
        self.assertAlmostEqual(b - a, 16 * 5.0, places=6)


class TestOtherShapes(unittest.TestCase):
    def test_every_predefined_shape_plans(self):
        for name in ('line', 'square', 'rectangle', 'triangle', 'circle', 'star', 'figure8', 'heart', 'zigzag'):
            p = dp.plan_dots(sg.load_shape(name, SHAPES), 0.40, 0.10, AHEAD)
            self.assertGreater(len(p.dots), 2, name)
            for d, pose in zip(p.dots, p.poses):
                x, y = dp.dot_world(pose, AHEAD)
                self.assertAlmostEqual(x, d.x, places=9)

    def test_circle_heading_follows_the_tangent(self):
        p = dp.plan_dots(sg.load_shape('circle', SHAPES), 0.40, 0.10, AHEAD)
        for a, b in zip(p.dots, p.dots[1:]):
            chord = math.atan2(b.y - a.y, b.x - a.x)
            self.assertLess(abs(sg.wrap_angle(chord - a.heading)), 0.6)


class TestRefusals(unittest.TestCase):
    def test_bad_inputs(self):
        for kw in ({'size': 0.01, 'spacing': 0.01}, {'size': 0.4, 'spacing': 0.0}, {'size': 0.4, 'spacing': 0.5}):
            with self.assertRaises(ValueError):
                dp.plan_dots(square(), kw['size'], kw['spacing'], AHEAD)
        with self.assertRaises(ValueError):
            dp.plan_dots(square(), 0.4, 0.1, 0.0)


class TestFrames(unittest.TestCase):
    def test_to_odom_rotates_and_translates(self):
        o = dp.to_odom(dp.Pose(1.0, 0.0, 0.0), (2.0, 3.0, math.pi / 2))
        self.assertAlmostEqual(o.x, 2.0)
        self.assertAlmostEqual(o.y, 4.0)
        self.assertAlmostEqual(o.yaw, math.pi / 2)


if __name__ == '__main__':
    unittest.main()
