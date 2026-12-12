#!/usr/bin/env python3
# Unit tests for the pure helpers in ui/server.py (no ROS, no robot).
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as ui  # noqa: E402


class TestHostChecks(unittest.TestCase):
    def test_local_hosts_ok(self):
        for h in ('localhost:8000', '127.0.0.1:8000', '127.0.0.1', '[::1]:8000', 'LOCALHOST'):
            self.assertTrue(ui.host_ok(h), h)

    def test_other_hosts_refused(self):
        for h in ('evil.example.com', 'evil.example.com:8000', '192.168.1.5:8000', '', None, 'localhost.evil.com'):
            self.assertFalse(ui.host_ok(h), h)

    def test_extra_host_allowed_only_when_given(self):
        self.assertFalse(ui.host_ok('10.0.0.7:8000'))
        self.assertTrue(ui.host_ok('10.0.0.7:8000', ['10.0.0.7']))

    def test_origin(self):
        self.assertTrue(ui.origin_ok(None))
        self.assertTrue(ui.origin_ok('http://localhost:8000'))
        self.assertFalse(ui.origin_ok('http://evil.example.com'))
        self.assertFalse(ui.origin_ok('null'))


class TestPlanParse(unittest.TestCase):
    def test_square(self):
        text = ('shape square, size 0.40 m, 16 dots 0.10 m apart, dots 0.262 m ahead of the base, closed\n'
                'floor the robot body needs: 1.18 x 1.08 m (x -0.15..1.03, y -0.34..0.74, robot start at 0, 0, facing +x)\n'
                'dots cover 0.40 x 0.40 m; base speed 0.08 m/s, turns 0.40 rad/s; about 280 s\n')
        self.assertEqual(ui.parse_plan(text), {'dots': 16, 'floor_w': 1.18, 'floor_h': 1.08, 'seconds': 280})

    def test_garbage(self):
        self.assertEqual(ui.parse_plan('nothing useful'), {})


class TestSummarize(unittest.TestCase):
    def test_running_progress(self):
        s = ui.summarize(['setup check OK', 'dot  3/16: turn +0 deg, move 0.100 m'], None, False, True)
        self.assertEqual((s['state'], s['dot'], s['dots']), ('running', 3, 16))

    def test_done(self):
        lines = ['dot 16/16: turn +0 deg, move 0.100 m',
                 'finished 16 dot(s). Dot position error from odometry (m): mean 0.012, max 0.031']
        s = ui.summarize(lines, 0, False, False)
        self.assertEqual(s['state'], 'done')
        self.assertAlmostEqual(s['error_max'], 0.031)

    def test_user_stop(self):
        self.assertEqual(ui.summarize(['dot 2/16: x'], 130, True, False)['state'], 'stopped')

    def test_setup_refused_reports_the_reasons(self):
        lines = ['ABORTED: marker setup check failed, nothing moved:', '  - grip is 30.0 h old (limit 24 h)',
                 'run `python3 arm/marker_dot.py all` first']
        s = ui.summarize(lines, 2, False, False)
        self.assertEqual(s['state'], 'failed')
        self.assertIn('grip is 30.0 h old', s['message'])

    def test_idle(self):
        self.assertEqual(ui.summarize([], None, False, False)['state'], 'idle')


class TestJobRules(unittest.TestCase):
    def test_unknown_shape_refused(self):
        ok, msg = ui.Job().start('star; rm -rf /')
        self.assertFalse(ok)

    def test_only_square_and_triangle(self):
        self.assertEqual(ui.ALLOWED, {'square', 'triangle'})


if __name__ == '__main__':
    unittest.main()
