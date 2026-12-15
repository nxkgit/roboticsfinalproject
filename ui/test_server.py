#!/usr/bin/env python3
# Unit tests for the pure helpers in ui/server.py (no ROS, no robot).
import os
import re
import sys
import threading
import time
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

    def test_only_the_listed_shapes(self):
        self.assertEqual(ui.ALLOWED, {'square', 'triangle', 'smiley', 'star'})


class TestWordJobs(unittest.TestCase):
    def test_bad_words_never_start_a_process(self):
        for bad in ('', 'AB1', 'ABCDEFGHIJK', '--help', 'A; rm -rf /'):
            ok, msg = ui.Job().start('', bad)
            self.assertFalse(ok, bad)

    def test_word_is_validated_and_uppercased(self):
        self.assertEqual(ui.letters.clean_word('hi'), 'HI')


class TestSetupPrompts(unittest.TestCase):
    def test_real_prompts_are_recognised(self):
        cases = [('Type YES to continue: ', 'confirm'),
                 ('Press Enter when the marker is in place and you are holding it: ', 'insert'),
                 ('   Enter = close 10 deg, 5 = close 5 deg, d = marker is held firmly, o = reopen: ', 'grip'),
                 ('   model z=0.034 m (+34 mm vs floor).  Enter = down 4 mm, 2 = down 2 mm, t = marker touches floor, q = lift and quit: ', 'probe'),
                 ('   Backed off 2 mm. Does the marker still touch the floor? t = yes, Enter = no: ', 'refine')]
        for text, want in cases:
            self.assertEqual(ui.find_prompt(text)[0], want, text)
        self.assertEqual(ui.find_prompt('   to hand-over pose      servo error max 1.2 deg')[0], None)

    def test_probe_prompt_reports_the_step(self):
        pid, m = ui.find_prompt('model z=0.010 m (+10 mm vs floor).  Enter = down 4 mm, 2 = down 2 mm, t = marker touches floor, q = lift and quit: ')
        self.assertEqual((int(m.group(1)), int(m.group(2))), (10, 4))

    def test_every_key_maps_to_a_safe_answer(self):
        for pid, keys in ui.SETUP_KEYS.items():
            self.assertIn(pid, [p for p, _ in ui.SETUP_PROMPTS])
            for text in keys.values():
                self.assertIn(text, ('', 'YES', 'd', 'o', 't', 'q', '2', '5'))

    def test_summarize_setup(self):
        self.assertEqual(ui.summarize(['done: 1 dot(s)'], 0, False, False, 'setup')['state'], 'done')
        self.assertEqual(ui.summarize(['no touch recorded; the marker is back at hover.'], 1, False, False, 'setup')['state'], 'failed')


class TestPromptsMatchTheScript(unittest.TestCase):
    """The server recognises the setup's prompts by their wording. If arm/marker_dot.py changes a prompt and
    server.py does not, the page waits forever. This reads every input() prompt from the script and checks it."""

    def test_every_prompt_in_marker_dot_is_recognised(self):
        import ast
        src = open(os.path.join(ui.REPO, 'arm', 'marker_dot.py')).read()
        found = []
        for node in ast.walk(ast.parse(src)):
            if isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'input' and node.args:
                arg = node.args[0]
                fmt = arg.left if isinstance(arg, ast.BinOp) else arg
                self.assertIsInstance(fmt, ast.Constant, 'prompt must be a literal so the server can match it')
                text = re.sub(r'%\+[0-9.]*[dfg]', '+10', fmt.value)      # signed numbers print as +10
                text = re.sub(r'%[-0-9.]*[dfsg]', '10', text)
                found.append(text)
        self.assertGreaterEqual(len(found), 5)
        for text in found:
            self.assertIsNotNone(ui.find_prompt(text)[0], 'the server does not recognise this prompt: %r' % text)


class TestArmLock(unittest.TestCase):
    def test_setup_check_does_not_read_the_arm_while_a_run_is_going(self):
        calls = []
        real_read, real_running = ui.Probe._read_setup_status, ui.JOB.running
        ui.Probe._read_setup_status = staticmethod(lambda: calls.append(1) or {'ok': False})
        try:
            ui.JOB.running = lambda: True
            self.assertTrue(ui.Probe.setup_check().get('busy'))
            self.assertEqual(calls, [])                      # the arm was not touched
            ui.JOB.running = lambda: False
            ui.Probe.setup_check()
            self.assertEqual(calls, [1])
        finally:
            ui.Probe._read_setup_status, ui.JOB.running = real_read, real_running

    def test_a_check_in_flight_delays_the_start_of_a_run(self):
        started, release, order = threading.Event(), threading.Event(), []
        real_read = ui.Probe._read_setup_status

        def slow():
            started.set()
            release.wait(5)
            order.append('check done')
            return {'ok': True}
        ui.Probe._read_setup_status = staticmethod(slow)
        try:
            t = threading.Thread(target=ui.Probe.setup_check)
            t.start()
            self.assertTrue(started.wait(5))

            def start_run():
                with ui.ARM_LOCK:                              # what the POST handlers do before JOB.start
                    order.append('run starts')
            u = threading.Thread(target=start_run)
            u.start()
            time.sleep(0.2)
            self.assertEqual(order, [])                      # the run waits for the check
            release.set()
            t.join(5)
            u.join(5)
            self.assertEqual(order, ['check done', 'run starts'])
        finally:
            ui.Probe._read_setup_status = real_read


class TestInteractiveJob(unittest.TestCase):
    """Drives Job with a fake script that prints the setup's prompts (no robot, no ROS)."""
    FAKE = ("import sys\n"
            "print('=== grip ===')\n"
            "a = input('Type YES to continue: ')\n"
            "b = input('   Enter = close 10 deg, 5 = close 5 deg, d = marker is held firmly, o = reopen: ')\n"
            "print('got', repr(a), repr(b))\n"
            "print('done: 1 dot(s)')\n")

    def setUp(self):                      # never write over the real run log
        import tempfile
        self._log = ui.LOG_PATH
        ui.LOG_PATH = os.path.join(tempfile.mkdtemp(), 'ui_test.log')

    def tearDown(self):
        ui.LOG_PATH = self._log

    def wait(self, cond, t=5.0):
        t0 = time.time()
        while time.time() - t0 < t:
            if cond():
                return True
            time.sleep(0.02)
        return False

    def test_prompt_answer_and_finish(self):
        job = ui.Job()
        job._spawn('setup', [sys.executable, '-u', '-c', self.FAKE])
        self.assertTrue(self.wait(lambda: job.snapshot()['prompt'] == 'confirm'))
        self.assertFalse(job.send('lower')[0])             # wrong answer for this step is refused
        self.assertTrue(job.send('yes')[0])
        self.assertTrue(self.wait(lambda: job.snapshot()['prompt'] == 'grip'))
        self.assertTrue(job.send('firm')[0])
        self.assertTrue(self.wait(lambda: job.snapshot()['state'] == 'done'))
        snap = job.snapshot()
        self.assertIn("got 'YES' 'd'", snap['log'])
        self.assertIsNone(snap['prompt'])
        self.assertFalse(job.send('yes')[0])               # nothing is waiting any more

    def test_cannot_start_two(self):
        job = ui.Job()
        job._spawn('setup', [sys.executable, '-u', '-c', self.FAKE])
        self.assertFalse(job.start_setup()[0])
        self.assertFalse(job.start('square')[0])
        job.stop()


if __name__ == '__main__':
    unittest.main()
