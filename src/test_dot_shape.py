#!/usr/bin/env python3
# Tests for dot_shape.py's command line and dry run (no ROS, nothing moves).
import contextlib
import io
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dot_shape as ds  # noqa: E402


def run(argv):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = ds.main(argv)
    return code, out.getvalue()


class TestCli(unittest.TestCase):
    def test_speed_and_turn_are_capped(self):
        a = ds.parse_args(['square', '--speed', '5', '--turn', '9'])
        self.assertEqual(a.speed, ds.MAX_LINEAR)
        self.assertEqual(a.turn, ds.MAX_ANGULAR)

    def test_dry_run_square(self):
        code, out = run(['square', '--dry-run', '--dot-ahead', '0.29'])
        self.assertEqual(code, 0)
        self.assertIn('16 dots', out)
        self.assertIn('dry run: nothing moved', out)

    def test_dry_run_uses_no_ros(self):
        run(['square', '--dry-run', '--dot-ahead', '0.29'])
        self.assertNotIn('rospy', sys.modules)

    def test_unknown_shape_refused(self):
        code, out = run(['nosuchshape', '--dry-run', '--dot-ahead', '0.29'])
        self.assertEqual(code, 1)

    def test_bad_size_refused(self):
        code, out = run(['square', '--dry-run', '--dot-ahead', '0.29', '--size', '0.01', '--spacing', '0.01'])
        self.assertEqual(code, 1)
        self.assertIn('refused', out)

    def test_bigger_square_needs_more_floor(self):
        _, small = run(['square', '--dry-run', '--dot-ahead', '0.29', '--size', '0.3'])
        _, big = run(['square', '--dry-run', '--dot-ahead', '0.29', '--size', '0.6', '--spacing', '0.15'])
        w = lambda t: float(t.split('needs: ')[1].split(' x ')[0])  # noqa: E731
        self.assertGreater(w(big), w(small))


if __name__ == '__main__':
    unittest.main()
