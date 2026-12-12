#!/usr/bin/env python3
# Unit tests for marker_geometry.py and marker_dot.py's argument handling (no ROS needed).
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_geometry as ag  # noqa: E402
import marker_dot as md  # noqa: E402
import marker_geometry as mg  # noqa: E402


class TestServoMapping(unittest.TestCase):
    def test_home_is_90(self):
        self.assertEqual(mg.q_to_servo([0] * 5), [90.0] * 5)

    def test_round_trip(self):
        q = [0.3, -0.6, 1.0, -1.2, 0.1]
        for a, b in zip(mg.servo_to_q(mg.q_to_servo(q)), q):
            self.assertAlmostEqual(a, b)

    def test_out_of_range_refused(self):
        with self.assertRaises(mg.PlanError):
            mg.check_servo_path([[90, 90, 90, 190, 90, 30]])


class TestSpot(unittest.TestCase):
    def test_spot_exists_for_short_markers(self):
        for po in (0.04, 0.06, 0.08):
            s = mg.find_spot(po)
            self.assertIsNotNone(s, po)
            x, el, lo, hi = s
            self.assertTrue(lo <= x <= hi)
            self.assertTrue(mg.spot_ok(x, 0.0, 0.0, 0.03, po, el))

    def test_ik_puts_tip_on_floor(self):
        x, el, _, _ = mg.find_spot(0.06)
        q = mg.solve_el((x, 0.0, 0.0), 0.06, el)
        tip, _ = ag.tip(q, 0.06)
        self.assertAlmostEqual(tip[2], 0.0, places=3)
        self.assertAlmostEqual(tip[0], x, places=3)
        self.assertAlmostEqual(tip[1], 0.0, places=3)

    def test_unreachable_floor_is_refused(self):
        with self.assertRaises(mg.PlanError):
            mg.solve_el((0.45, 0.0, 0.0), 0.06, mg.PEN_DOWN)
        self.assertFalse(mg.reachable(0.45, 0.0, 0.0, 0.03, 0.06)[0])

    def test_servos_stay_in_range_over_the_dot_move(self):
        x, el, _, _ = mg.find_spot(0.06)
        qh = mg.solve_el((x, 0.0, 0.03), 0.06, el)
        path = mg.vertical_path(x, 0.0, 0.03, 0.0, 0.06, qh, 0.002, el)
        mg.check_servo_path([mg.q_to_servo(q) for q in path])
        self.assertEqual(len(path), 15)

    def test_vertical_path_goes_straight_down(self):
        x, el, _, _ = mg.find_spot(0.06)
        qh = mg.solve_el((x, 0.0, 0.03), 0.06, el)
        for q, z in zip(mg.vertical_path(x, 0.0, 0.03, 0.0, 0.06, qh, 0.002, el),
                        [0.03 - 0.002 * i for i in range(1, 16)]):
            t, _ = ag.tip(q, 0.06)
            self.assertAlmostEqual(t[2], z, places=3)
            self.assertAlmostEqual(t[0], x, places=3)

    def test_no_spot_when_nothing_reachable(self):
        self.assertIsNone(mg.find_spot(0.06, floor_z=-0.2))


class TestMoves(unittest.TestCase):
    def test_joint_moves_step_limit_and_end(self):
        a, b = [90.0] * 6, [100.0, 90, 70, 90, 90, 30]
        moves = mg.joint_moves(a, b, 2.0)
        self.assertEqual(moves[-1], b)
        prev = a
        for m in moves:
            self.assertLessEqual(max(abs(u - v) for u, v in zip(m, prev)), 2.0 + 1e-9)
            prev = m


class TestReadback(unittest.TestCase):
    def test_retries_failed_read(self):
        reads = iter([[-1.0, 90, 90, 90, 90, 30], [90, 90, 90, -1.0, 90, 30], [91, 90, 90, 90, 90, 30]])
        self.assertEqual(mg.read_valid(lambda: next(reads), sleep=lambda t: None)[0], 91)

    def test_gives_up_after_repeated_failures(self):
        with self.assertRaises(RuntimeError):
            mg.read_valid(lambda: [-1.0] * 6, tries=3, sleep=lambda t: None)


class TestClearance(unittest.TestCase):
    def test_hover_move_ok_and_floor_dive_refused(self):
        a = [90.0, 78.0, 8.0, 5.0, 90.0, 141.0]
        x, el, _, _ = mg.find_spot(0.09, 0.0, 0.04)
        b = mg.q_to_servo(mg.solve_el((x, 0.0, 0.04), 0.09, el)) + [141.0]
        self.assertGreater(mg.check_clearance(a, b, 0.09, 0.0), 0.008)
        with self.assertRaises(mg.PlanError):
            mg.check_clearance(a, b, 0.09, 0.0, slack=0.2)      # marker far longer than assumed
        with self.assertRaises(mg.PlanError):
            mg.check_clearance(a, b, 0.09, 0.05)               # floor 5 cm higher than assumed


class TestDots(unittest.TestCase):
    def test_dots_on_line_are_spaced(self):
        spec = {'name': 'line', 'start': [0.0, 0.0], 'segments': [{'type': 'line', 'to': [1.0, 0.0]}]}
        dots = mg.dots_for_shape(spec, 0.10, 0.02, (0.24, 0.0))
        self.assertEqual(len(dots), 6)
        for a, b in zip(dots, dots[1:]):
            self.assertAlmostEqual(math.hypot(b[0] - a[0], b[1] - a[1]), 0.02, places=6)

    def test_order_starts_at_first(self):
        d = [(0, 0), (3, 0), (1, 0), (2, 0)]
        self.assertEqual(mg.order_dots(d), [(0, 0), (1, 0), (2, 0), (3, 0)])


class TestFlow(unittest.TestCase):
    def test_all_runs_stages_in_order_and_dots_with_measured_offset(self):
        calls, saved = [], {}
        orig = (md.stage_grip, md.stage_lift, md.stage_probe, md.stage_dot, md.load_calib, md.confirm)
        try:
            md.stage_grip = lambda a, arm: calls.append('grip') or 0
            md.stage_lift = lambda a, arm: calls.append('lift') or 0
            md.stage_probe = lambda a, arm: calls.append('probe') or saved.update(pen_offset=0.094) or 0
            md.stage_dot = lambda a, arm: calls.append('dot %.3f' % a.pen_offset) or 0
            md.load_calib = lambda: saved
            md.confirm = lambda a, text: calls.append('confirm')
            a = md.parse_args(['all', '--pen-offset', '0.09'])
            self.assertEqual(md.run_all(a, None), 0)
        finally:
            (md.stage_grip, md.stage_lift, md.stage_probe, md.stage_dot, md.load_calib, md.confirm) = orig
        self.assertEqual(calls, ['confirm', 'grip', 'lift', 'probe', 'dot 0.094'])

    def test_all_stops_if_a_stage_fails(self):
        calls = []
        orig = (md.stage_grip, md.stage_lift, md.stage_probe, md.stage_dot, md.confirm)
        try:
            md.stage_grip = lambda a, arm: calls.append('grip') or 1
            md.stage_lift = lambda a, arm: calls.append('lift') or 0
            md.stage_probe = lambda a, arm: calls.append('probe') or 0
            md.stage_dot = lambda a, arm: calls.append('dot') or 0
            md.confirm = lambda a, text: None
            self.assertEqual(md.run_all(md.parse_args(['all', '--pen-offset', '0.09']), None), 1)
        finally:
            (md.stage_grip, md.stage_lift, md.stage_probe, md.stage_dot, md.confirm) = orig
        self.assertEqual(calls, ['grip'])

    def test_all_needs_pen_offset(self):
        with self.assertRaises(SystemExit):
            md.parse_args(['all'])


class TestArgs(unittest.TestCase):
    def test_pen_offset_required_for_motion(self):
        for stage in ('probe', 'spot'):
            with self.assertRaises(SystemExit):
                md.parse_args([stage])

    def test_caps(self):
        a = md.parse_args(['probe', '--pen-offset', '0.06', '--joint-speed', '999', '--descent-speed', '1'])
        self.assertEqual(a.joint_speed, 30.0)
        self.assertEqual(a.descent_speed, 0.02)

    def test_grip_clamped(self):
        a = md.parse_args(['grip', '--grip-open', '5', '--grip-closed', '500'])
        self.assertEqual((a.grip_open, a.grip_closed), (30.0, 180.0))

    def test_choose_spot_refuses_far_x(self):
        a = md.parse_args(['probe', '--pen-offset', '0.06', '--x', '0.40', '--elevation', '90'])
        with self.assertRaises(mg.PlanError):
            md.choose_spot(a, 0.06)


class TestSetupPreflight(unittest.TestCase):
    NOW = 1_000_000.0
    GOOD = {'grip': 150.0, 'grip_read': 148.0, 'grip_time': NOW - 600, 'pen_offset': 0.1, 'probe_time': NOW - 300}

    def test_good(self):
        self.assertEqual(mg.setup_problems(self.GOOD, self.NOW, 150.0), [])

    def test_never_run(self):
        self.assertTrue(mg.setup_problems({}, self.NOW, 150.0))

    def test_old_calibration_without_stamps_refused(self):
        old = {'grip': 150.0, 'pen_offset': 0.1}
        self.assertTrue(any('time stamp' in p for p in mg.setup_problems(old, self.NOW, 150.0)))

    def test_stale(self):
        c = dict(self.GOOD, grip_time=self.NOW - 25 * 3600)
        self.assertTrue(any('old' in p for p in mg.setup_problems(c, self.NOW, 148.0)))

    def test_marker_dropped(self):
        self.assertTrue(any('dropped' in p for p in mg.setup_problems(self.GOOD, self.NOW, 30.0)))

    def test_unreadable(self):
        self.assertTrue(mg.setup_problems(self.GOOD, self.NOW, None))

    def test_checks_split_the_three_things(self):
        self.assertEqual(mg.setup_checks(self.GOOD, self.NOW, 148.0), {'gripped': True, 'probed': True, 'holding': True})
        self.assertEqual(mg.setup_checks({}, self.NOW, 148.0), {'gripped': False, 'probed': False, 'holding': False})
        no_probe = {k: v for k, v in self.GOOD.items() if k not in ('pen_offset', 'probe_time')}
        self.assertEqual(mg.setup_checks(no_probe, self.NOW, 148.0), {'gripped': True, 'probed': False, 'holding': True})
        self.assertFalse(mg.setup_checks(self.GOOD, self.NOW, 30.0)['holding'])
        self.assertFalse(mg.setup_checks(self.GOOD, self.NOW, None)['holding'])

    def test_low_hover_needs_the_probed_margin(self):
        # 15 mm hover (fast dots): refused with the 20 mm unmeasured-marker margin, fine with the 6 mm probed one.
        po = 0.096
        a = mg.q_to_servo(mg.solve_el((0.218, 0.0, 0.015), po, -math.pi / 2)) + [150.0]
        with self.assertRaises(mg.PlanError):
            mg.check_clearance(a, a, po, 0.0, slack=0.02)
        self.assertGreater(mg.check_clearance(a, a, po, 0.0, slack=0.006), 0.008)

    def test_hover_passes_the_clearance_with_servo_sag(self):
        # The real arm rests ~2 deg low on joints 2 and 3 after a move (measured). A 15 mm hover then fails the
        # clearance check from a cold start; the 22 mm default passes with margin.
        po = 0.096

        def pose(h, sag):
            q = mg.q_to_servo(mg.solve_el((0.244 if h > 0.02 else 0.218, 0.0, h), po, math.radians(-85 if h > 0.02 else -90))) + [146.0]
            return [q[0], q[1] - sag * 2.0, q[2] - sag * 1.5, q[3] + sag * 0.5, q[4], q[5]], q
        sagged, target = pose(0.022, 1.0)
        self.assertGreater(mg.check_clearance(sagged, target, po, 0.0, slack=0.006), 0.008)

    def test_move_from_a_low_parked_pose_is_allowed_if_it_does_not_go_lower(self):
        # Measured: after a run the arm sat at [90, 63, 18, 6, 90, 146] (tip ~9 mm up). With a 6 mm margin the pose
        # itself fails the 8 mm rule, which used to refuse every move out of it (the UI run that would not start).
        po = 0.096
        parked = [90.0, 63.0, 18.0, 6.0, 90.0, 146.0]
        up = mg.q_to_servo(mg.solve_el((0.244, 0.0, 0.022), po, math.radians(-85))) + [146.0]
        self.assertGreater(mg.check_clearance(parked, up, po, 0.0, slack=0.006), 0.002)
        # ... but a move that takes the tip lower than the parked pose is still refused.
        lower = mg.q_to_servo(mg.solve_el((0.218, 0.0, 0.003), po, math.radians(-90))) + [146.0]
        with self.assertRaises(mg.PlanError):
            mg.check_clearance(parked, lower, po, 0.0, slack=0.006)
        # and a pose whose margined tip is at the floor is never allowed
        floor = mg.q_to_servo(mg.solve_el((0.218, 0.0, 0.0), po, math.radians(-90))) + [146.0]
        with self.assertRaises(mg.PlanError):
            mg.check_clearance(floor, floor, po, 0.0, slack=0.006)

    def test_grip_starts_at_125_then_steps_10(self):
        import tempfile

        class FakeArm(object):
            def __init__(self):
                self.cmd = [90.0] * 5 + [30.0]
                self.grip_targets = []

            def move(self, target6, deg_s=None, label='move'):
                self.cmd = list(target6)
                self.grip_targets.append(target6[5])

            def read(self):
                return list(self.cmd)

        answers = iter(['', '', '', 'd'])           # marker in place, close more, close more, firm
        real_input, real_calib = md.__dict__.get('input'), md.CALIB
        md.CALIB = os.path.join(tempfile.mkdtemp(), 'calib.json')   # never touch the real calibration
        md.input = lambda prompt='': next(answers)
        try:
            arm = FakeArm()
            a = md.parse_args(['grip', '--yes'])
            self.assertEqual(md.stage_grip(a, arm), 0)
        finally:
            md.CALIB = real_calib
            if real_input is None:
                del md.input
            else:
                md.input = real_input
        self.assertEqual(arm.grip_targets[-4:], [30.0, 125.0, 135.0, 145.0])   # open, jump to 125, then 10 per press
        self.assertEqual(arm.cmd[5], 145.0)

    def _probe(self, answers, hover=0.03):
        """Run stage_probe against a fake arm; returns (saved pen offset, guess, elevation)."""
        import json
        import tempfile

        class FakeArm(object):
            def __init__(self, pose):
                self.cmd = list(pose)

            def move(self, target6, deg_s=None, label='move'):
                self.cmd = list(target6)

            def follow(self, qs, grip, dt, label='path'):
                self.cmd = mg.q_to_servo(qs[-1]) + [grip]

            def read(self):
                return list(self.cmd)

        a = md.parse_args(['probe', '--pen-offset', '0.09', '--hover', str(hover), '--yes'])
        x, el = md.choose_spot(a, 0.09)
        arm = FakeArm(mg.q_to_servo(mg.solve_el((x, 0.0, hover), 0.09, el)) + [150.0])   # already at hover
        it = iter(answers)
        real_input, real_calib = md.__dict__.get('input'), md.CALIB
        md.CALIB = os.path.join(tempfile.mkdtemp(), 'calib.json')         # never touch the real calibration
        md.input = lambda prompt='': next(it)
        try:
            self.assertEqual(md.stage_probe(a, arm), 0)
            saved = json.load(open(md.CALIB))
        finally:
            md.CALIB = real_calib
            if real_input is None:
                del md.input
            else:
                md.input = real_input
        return saved['pen_offset'], el

    def test_probe_result_follows_the_last_touching_height_not_the_push(self):
        # Hover 30 mm, 4 mm steps: prompts come at z = 26, 22, 18, 14, 10, 6 mm.
        # (a) say "touches" at 14, back off to 16 mm: not touching -> contact 14 mm.
        off_a, el = self._probe(['', '', '', 't', ''])
        self.assertAlmostEqual(off_a, 0.09 + 0.014 / abs(math.sin(el)), places=6)
        # (b) push on to 6 mm, say "touches", then back off in 2 mm steps: still touching at 8 and 10, not at 12
        #     -> contact 10 mm. The 8 mm of extra push does not end up in the saved length.
        off_b, _ = self._probe(['', '', '', '', '', 't', 't', 't', ''])
        self.assertAlmostEqual(off_b, 0.09 + 0.010 / abs(math.sin(el)), places=6)

    def test_probe_2mm_button_lowers_2_mm_on_the_next_step(self):
        # z = 26 after the first 4 mm step; answer '2' -> the next step is 2 mm -> z = 24; say "touches"; 26: not touching.
        off, el = self._probe(['2', 't', ''])
        self.assertAlmostEqual(off, 0.09 + 0.024 / abs(math.sin(el)), places=6)
        # without the 2 button the same two answers would stop at z = 22 mm
        off4, _ = self._probe(['', 't', ''])
        self.assertAlmostEqual(off4, 0.09 + 0.022 / abs(math.sin(el)), places=6)

    def test_grip_5_degree_button(self):
        import tempfile

        class FakeArm(object):
            def __init__(self):
                self.cmd = [90.0] * 5 + [30.0]
                self.targets = []

            def move(self, target6, deg_s=None, label='move'):
                self.cmd = list(target6)
                self.targets.append(target6[5])

            def read(self):
                return list(self.cmd)
        # insert -> 125; at 125 answer '5' -> 130; Enter -> 140 (10); '5' -> 145; 'd'
        answers = iter(['', '5', '', '5', 'd'])
        real_input, real_calib = md.__dict__.get('input'), md.CALIB
        md.CALIB = os.path.join(tempfile.mkdtemp(), 'calib.json')
        md.input = lambda prompt='': next(answers)
        try:
            arm = FakeArm()
            self.assertEqual(md.stage_grip(md.parse_args(['grip', '--yes']), arm), 0)
        finally:
            md.CALIB = real_calib
            if real_input is None:
                del md.input
            else:
                md.input = real_input
        self.assertEqual(arm.targets[-5:], [30.0, 125.0, 130.0, 140.0, 145.0])

    def test_dot_spot_is_the_spot_the_probe_measured(self):
        import json
        import tempfile
        real_calib = md.CALIB
        md.CALIB = os.path.join(tempfile.mkdtemp(), 'calib.json')       # never touch the real calibration
        try:
            a = md.parse_args(['dot', '--pen-offset', '0.092', '--hover', '0.022', '--yes'])
            json.dump({'x': 0.244, 'elevation': -math.radians(85)}, open(md.CALIB, 'w'))
            x, el, from_probe = md.calibrated_spot(a, 0.092)
            self.assertTrue(from_probe)
            self.assertEqual((x, round(math.degrees(el))), (0.244, -85))
            json.dump({'x': 0.40, 'elevation': -math.radians(85)}, open(md.CALIB, 'w'))     # out of reach: fall back
            self.assertFalse(md.calibrated_spot(a, 0.092)[2])
            json.dump({}, open(md.CALIB, 'w'))                                              # nothing saved: fall back
            self.assertFalse(md.calibrated_spot(a, 0.092)[2])
        finally:
            md.CALIB = real_calib

    def test_failed_service_call_is_retried_not_fatal(self):
        class Rospy(object):
            class ServiceException(Exception):
                pass
        calls = []

        class FakeSrv(object):
            def __call__(self, _):
                calls.append(1)
                if len(calls) < 3:
                    raise Rospy.ServiceException('service [/CurrentAngle] returned no response')
                return type('R', (), {'angles': [90, 90, 90, 90, 90, 150]})()
        arm = md.Arm.__new__(md.Arm)
        arm.rospy, arm.srv = Rospy, FakeSrv()
        real_read_valid = mg.read_valid
        mg.read_valid = lambda fn, tries=6, wait=0.05, sleep=None: real_read_valid(fn, tries, wait, sleep=lambda t: None)
        try:
            self.assertEqual(arm.read()[5], 150.0)
        finally:
            mg.read_valid = real_read_valid
        self.assertEqual(len(calls), 3)

    def test_grip_start_zero_steps_up_from_open(self):
        a = md.parse_args(['grip', '--grip-start', '0'])
        self.assertIsNone(a.grip_start)
        self.assertEqual(md.parse_args(['grip']).grip_start, 125.0)

    def test_setup_steps_default_to_10_deg_and_4_mm(self):
        a = md.parse_args(['dot', '--pen-offset', '0.09'])
        self.assertEqual((a.grip_step, a.probe_step), (10.0, 4.0))
        self.assertEqual(md.parse_args(['dot', '--pen-offset', '0.09', '--probe-step', '2']).probe_step, 2.0)
        self.assertEqual(md.parse_args(['dot', '--pen-offset', '0.09', '--probe-step', '3.5']).probe_step, 4.0)
        self.assertEqual(md.parse_args(['dot', '--pen-offset', '0.09', '--grip-step', '50']).grip_step, 15.0)

    def test_future_stamp(self):
        c = dict(self.GOOD, probe_time=self.NOW + 3600)
        self.assertTrue(any('future' in p for p in mg.setup_problems(c, self.NOW, 148.0)))


if __name__ == '__main__':
    unittest.main()
