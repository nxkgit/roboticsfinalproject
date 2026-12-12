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
        for name in ('line', 'square', 'rectangle', 'triangle', 'circle', 'star', 'figure8', 'heart', 'zigzag', 'smiley'):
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


class TestStrokes(unittest.TestCase):
    """Shapes with several strokes (`move` / `dot` segments), like the smiley face."""

    def test_split_strokes(self):
        spec = {'start': [0, 0], 'segments': [
            {'type': 'line', 'to': [1, 0]}, {'type': 'line', 'to': [1, 1]},
            {'type': 'move', 'to': [5, 5]}, {'type': 'dot'},
            {'type': 'move', 'to': [7, 5]}, {'type': 'line', 'to': [8, 5]}]}
        st = dp.split_strokes(spec)
        self.assertEqual([k for k, _ in st], ['line', 'dot', 'line'])
        self.assertEqual(st[0][1]['start'], [0, 0])
        self.assertEqual(len(st[0][1]['segments']), 2)
        self.assertEqual(st[1][1], (5.0, 5.0))
        self.assertEqual(st[2][1]['start'], [7.0, 5.0])

    def test_a_dot_continues_the_stroke_from_that_point(self):
        spec = {'start': [0, 0], 'segments': [{'type': 'line', 'to': [1, 0]}, {'type': 'dot'}, {'type': 'line', 'to': [2, 0]}]}
        st = dp.split_strokes(spec)
        self.assertEqual([k for k, _ in st], ['line', 'dot', 'line'])
        self.assertEqual(st[1][1], (1.0, 0.0))
        self.assertEqual(st[2][1]['start'], [1.0, 0.0])

    def test_moves_drop_no_dots_between_strokes(self):
        spec = {'start': [0, 0], 'segments': [{'type': 'line', 'to': [1, 0]}, {'type': 'move', 'to': [5, 0]}, {'type': 'line', 'to': [6, 0]}]}
        p = dp.plan_dots(spec, 0.60, 0.10, AHEAD)
        xs = sorted(round(d.x - p.dots[0].x, 3) for d in p.dots)
        self.assertFalse(any(0.11 < x < 0.49 for x in xs), xs)     # nothing in the gap between the strokes
        self.assertFalse(p.closed)

    def test_single_stroke_shapes_are_unchanged(self):
        p = dp.plan_dots(square(), 0.40, 0.10, AHEAD)
        self.assertEqual(len(p.dots), 16)
        self.assertTrue(p.closed)


class TestSmiley(unittest.TestCase):
    def setUp(self):
        self.spec = sg.load_shape('smiley', SHAPES)
        self.size, self.spacing = self.spec['dot_size'], self.spec['dot_spacing']
        self.p = dp.plan_dots(self.spec, self.size, self.spacing, 0.244)
        self.scale = self.size / 2.0                                   # the face is the longest side: diameter 2 units
        self.face = [d for d in self.p.dots if d.side == 0]
        self.cx = sum(d.x for d in self.face) / len(self.face)
        self.cy = sum(d.y for d in self.face) / len(self.face)

    def test_defaults_come_from_the_file(self):
        self.assertEqual((self.size, self.spacing), (0.36, 0.12))

    def test_face_is_a_ring_of_dots(self):
        self.assertEqual(len(self.face), 10)
        for d in self.face:
            self.assertAlmostEqual(math.hypot(d.x - self.cx, d.y - self.cy), self.scale, delta=0.004)

    def test_two_eyes_and_a_smile_inside_the_face(self):
        rest = [d for d in self.p.dots if d.side != 0]
        self.assertEqual(len(rest), 2 + 4)                             # 2 eyes, 4 mouth dots
        for d in rest:
            self.assertLess(math.hypot(d.x - self.cx, d.y - self.cy), self.scale * 0.8)
        eyes = [d for d in rest if d.side in (1, 2)]
        self.assertEqual(len(eyes), 2)
        self.assertAlmostEqual(math.hypot(eyes[0].x - eyes[1].x, eyes[0].y - eyes[1].y), 0.70 * self.scale, delta=0.002)

    def test_upright_for_someone_behind_the_robot(self):
        """Shape up (+y) points away from the robot (+x): eyes are further ahead than the mouth, the mouth curves down."""
        rest = [d for d in self.p.dots if d.side != 0]
        eyes_x = [d.x for d in rest if d.side in (1, 2)]
        mouth = [d for d in rest if d.side == 3]
        self.assertGreater(min(eyes_x), max(d.x for d in mouth) - 1e-9)
        ends = (mouth[0], mouth[-1])
        mid = min(mouth, key=lambda d: abs(d.y - (ends[0].y + ends[1].y) / 2))
        self.assertLess(mid.x, min(ends[0].x, ends[1].x) + 0.012)       # the middle of the smile sits lowest (smallest x)

    def test_face_is_ahead_of_the_robot_start(self):
        self.assertAlmostEqual(self.cx, self.scale, delta=0.02)      # the centre is one radius ahead of the first dot


class TestStar(unittest.TestCase):
    def test_ten_dots_one_per_vertex_and_lies_ahead(self):
        spec = sg.load_shape('star', SHAPES)
        p = dp.plan_dots(spec, spec['dot_size'], spec['dot_spacing'], 0.244)
        self.assertEqual(len(p.dots), 10)
        self.assertTrue(p.closed)
        cx = sum(d.x for d in p.dots) / 10
        self.assertGreater(cx, 0.2)
        top = max(p.dots, key=lambda d: d.x)                             # the top point of the star points away from the robot
        self.assertAlmostEqual(top.y, sum(d.y for d in p.dots) / 10, delta=0.02)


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
