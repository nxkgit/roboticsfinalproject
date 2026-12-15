#!/usr/bin/env python3
# ---------------------------------------------------------
# Local web UI: pick a shape, confirm the floor is clear, press Draw, watch progress, press Stop.
#
#   bash ~/run_ui.sh                       # starts the robot driver if needed, then this server
#   python3 ui/server.py --port 8000       # just the server (ROS must already be sourced and running)
#
# It runs src/dot_shape.py as a subprocess, so every safety check in that script still applies (setup
# check, speed caps, odometry watchdog). The UI's "floor is clear / hand near the power switch" tick box
# replaces the YES prompt (the UI passes --yes). Stop sends Ctrl-C to the script, which stops the base.
#
# Safety of the server itself: it listens on 127.0.0.1 only unless --host is given, accepts only JSON
# POSTs whose Host/Origin are this server, and only draws the shapes in SHAPES.
# Python standard library only; the page uses no outside resources, so it works offline.
# ---------------------------------------------------------
import argparse
import codecs
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(REPO, 'src'))
import letters  # noqa: E402
SHAPES = [{'id': 'square', 'label': 'Square'}, {'id': 'triangle', 'label': 'Triangle'},
          {'id': 'smiley', 'label': 'Smiley face'}, {'id': 'star', 'label': 'Star'}]
ALLOWED = {s['id'] for s in SHAPES}
LOG_PATH = os.path.expanduser('~/ros_logs/ui_last.log')
MAX_LINES = 2000
STOP_GRACE = 6.0        # s between Ctrl-C and a forced stop

PROGRESS_RE = re.compile(r'^dot\s+(\d+)/(\d+):')
DONE_RE = re.compile(r'^finished (\d+) dot\(s\)\. Dot position error from odometry \(m\): mean ([\d.]+), max ([\d.]+)')
PLAN_DOTS_RE = re.compile(r'(\d+) dots')
PLAN_FLOOR_RE = re.compile(r'floor the robot body needs: ([\d.]+) x ([\d.]+) m')
PLAN_TIME_RE = re.compile(r'about (\d+) s')

# Prompts of arm/marker_dot.py (they end the unfinished last line of its output) and the keys the page may send.
SETUP_PROMPTS = [
    ('refine', re.compile(r'Does the marker still touch the floor\? t = yes, Enter = no: $')),
    ('probe', re.compile(r'\(([+-]\d+) mm vs floor\)\.\s+Enter = down (\d+) mm, 2 = down 2 mm, t = marker touches floor, q = lift and quit: $')),
    ('grip', re.compile(r'Enter = close (\d+) deg, 5 = close 5 deg, d = marker is held firmly, o = reopen: $')),
    ('insert', re.compile(r'Press Enter when the marker is in place and you are holding it: $')),
    ('confirm', re.compile(r'Type YES to continue: $')),
]
SETUP_KEYS = {          # prompt id -> {key sent by the page: text written to the script}
    'confirm': {'yes': 'YES'},
    'insert': {'enter': ''},
    'grip': {'more': '', 'more5': '5', 'firm': 'd', 'reopen': 'o'},
    'probe': {'lower': '', 'lower2': '2', 'touch': 't', 'quit': 'q'},
    'refine': {'touching': 't', 'no': ''},
}


def find_prompt(partial):
    """(prompt id, regex match) if the unfinished last line of the script's output is one of its prompts."""
    for pid, rx in SETUP_PROMPTS:
        m = rx.search(partial)
        if m:
            return pid, m
    return None, None


# ---------------------------------------------------------
# Pure helpers (unit tested in test_server.py)
# ---------------------------------------------------------
def host_ok(host_header, extra_hosts=()):
    """True if a Host/Origin host (with optional port) is this server. Blocks DNS-rebinding and other sites."""
    if not host_header:
        return False
    h = host_header.strip().lower()
    if h.startswith('['):
        name = h[1:h.find(']')] if ']' in h else h
    else:
        name = h.rsplit(':', 1)[0] if ':' in h else h
    return name in ('localhost', '127.0.0.1', '::1') or name in [x.lower() for x in extra_hosts]


def origin_ok(origin, extra_hosts=()):
    if not origin:
        return True          # same-origin fetches from the page may omit it; Host is still checked
    u = urlparse(origin)
    return u.scheme in ('http', 'https') and host_ok(u.netloc, extra_hosts)


def parse_plan(text):
    """Dots, floor box (m) and time (s) from `dot_shape.py --dry-run` output."""
    out = {}
    m = PLAN_DOTS_RE.search(text)
    if m:
        out['dots'] = int(m.group(1))
    m = PLAN_FLOOR_RE.search(text)
    if m:
        out['floor_w'], out['floor_h'] = float(m.group(1)), float(m.group(2))
    m = PLAN_TIME_RE.search(text)
    if m:
        out['seconds'] = int(m.group(1))
    return out


def summarize(lines, code, stopped_by_user, running, kind='shape'):
    """State of a job from its output lines: dict(state, dot, dots, message, error_mean, error_max)."""
    dot = dots = 0
    done = None
    last_problem = None
    for ln in lines:
        m = PROGRESS_RE.match(ln)
        if m:
            dot, dots = int(m.group(1)), int(m.group(2))
        m = DONE_RE.match(ln)
        if m:
            done = (float(m.group(2)), float(m.group(3)))
        if ln.startswith(('ABORTED', 'STOPPED', 'refused', 'cannot load', 'no saved', 'the arm needs', 'reopened', 'no touch')):
            last_problem = ln
    # a multi-line setup message: keep the lines after "marker setup check failed"
    for i, ln in enumerate(lines):
        if 'marker setup check failed' in ln:
            last_problem = ' '.join(x.strip() for x in lines[i:i + 6] if x.strip().startswith(('ABORTED', '-', 'marker', 'run')) or 'setup check' in x)
    res = {'dot': dot, 'dots': dots, 'message': '', 'error_mean': None, 'error_max': None, 'kind': kind}
    if running:
        res['state'] = 'running'
    elif stopped_by_user:
        res['state'] = 'stopped'
        res['message'] = 'Stopped. The base stopped where it was.' if kind == 'shape' else 'Setup stopped. The arm stays where it is.'
    elif kind == 'setup' and code == 0 and any(ln.startswith('done:') for ln in lines):
        res['state'] = 'done'
        res['message'] = 'Marker gripped and measured.'
    elif code == 0 and done:
        res['state'] = 'done'
        res['error_mean'], res['error_max'] = done
        res['message'] = 'Finished %d dots.' % dot if dot else 'Finished.'
    elif code is None:
        res['state'] = 'idle'
    else:
        res['state'] = 'failed'
        res['message'] = last_problem or 'The run ended with an error (exit code %s).' % code
    return res


# ---------------------------------------------------------
# The one running job
# ---------------------------------------------------------
class Job(object):
    """One subprocess at a time: a shape run (dot_shape.py) or the interactive marker setup (marker_dot.py all)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None
        self.kind = 'shape'
        self.shape = None
        self.lines = []
        self.partial = ''
        self.prompt = None          # id of the prompt the setup is waiting at
        self.prompt_info = {}
        self.prompt_seq = 0         # counts prompts, so the page can tell two asks of the same question apart
        self.code = None
        self.stopped = False
        self.started = None

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def _spawn(self, kind, cmd, shape=None):
        self.lines, self.partial, self.prompt, self.prompt_info = [], '', None, {}
        self.code, self.stopped, self.shape, self.kind = None, False, shape, kind
        self.started = time.time()
        self.proc = subprocess.Popen(cmd, cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     stdin=subprocess.PIPE if kind == 'setup' else subprocess.DEVNULL,
                                     bufsize=0, start_new_session=True)
        threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()

    def start(self, shape, text=None):
        """Run a shape from SHAPES, or (text given) a word of 1-10 letters A-Z."""
        with self.lock:
            if self.running():
                return False, 'something is already running'
            script = [sys.executable, '-u', os.path.join(REPO, 'src', 'dot_shape.py')]
            if text is not None:
                try:
                    word = letters.clean_word(text)
                except ValueError as e:
                    return False, str(e)
                self._spawn('shape', script + ['--text', word, '--yes'], 'word ' + word)
                return True, ''
            if shape not in ALLOWED:
                return False, 'unknown shape'
            self._spawn('shape', script + [shape, '--yes'], shape)
            return True, ''

    def start_setup(self):
        with self.lock:
            if self.running():
                return False, 'something is already running'
            self._spawn('setup', [sys.executable, '-u', os.path.join(REPO, 'arm', 'marker_dot.py'), 'all',
                                  '--pen-offset', '0.09', '--hover', '0.03'])
            return True, ''

    def send(self, key):
        """Answer the setup's current prompt with one of the whitelisted keys."""
        with self.lock:
            if self.kind != 'setup' or not self.running() or self.prompt is None:
                return False, 'the setup is not waiting for an answer'
            text = SETUP_KEYS.get(self.prompt, {}).get(key)
            if text is None:
                return False, 'that answer does not fit this step'
            self.prompt, self.prompt_info = None, {}
            # a piped program does not echo the answer: log the finished prompt line with it
            self.lines.append('%s%s' % (self.partial.rstrip(), ' ' + text if text else ' (Enter)'))
            self.partial = ''
            try:
                self.proc.stdin.write((text + '\n').encode())
                self.proc.stdin.flush()
            except (OSError, ValueError):
                return False, 'the setup has ended'
            return True, ''

    def _read(self, proc):
        try:
            os.makedirs(os.path.dirname(LOG_PATH), exist_ok=True)
            log = open(LOG_PATH, 'w')
        except OSError:
            log = None
        dec = codecs.getincrementaldecoder('utf-8')('replace')
        while True:
            chunk = proc.stdout.read(4096)          # returns as soon as some output is there
            if not chunk:
                break
            text = self.partial + dec.decode(chunk)
            *done, rest = text.split('\n')
            with self.lock:
                self.lines.extend(x.rstrip('\r') for x in done)
                del self.lines[:-MAX_LINES]
                self.partial = rest
                if self.kind == 'setup':
                    pid, m = find_prompt(rest)
                    if pid and not self.prompt:
                        self.prompt_seq += 1
                    self.prompt = pid
                    self.prompt_info = ({'above_mm': int(m.group(1)), 'down_mm': int(m.group(2))} if pid == 'probe' else
                                        {'close_deg': int(m.group(1))} if pid == 'grip' else {})
            if log:
                for x in done:
                    log.write(x + '\n')
                log.flush()
        proc.wait()
        with self.lock:
            if self.partial:
                self.lines.append(self.partial)
                self.partial = ''
            self.prompt = None
            self.code = proc.returncode
        if log:
            log.close()

    def stop(self):
        """Ctrl-C to the script (it stops the base), then SIGTERM, then SIGKILL."""
        with self.lock:
            proc = self.proc
            if proc is None or proc.poll() is not None:
                return False
            self.stopped = True
        for sig, wait in ((signal.SIGINT, STOP_GRACE), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            t0 = time.time()
            while time.time() - t0 < wait:
                if proc.poll() is not None:
                    return True
                time.sleep(0.1)
        return True

    def snapshot(self, since=0):
        with self.lock:
            lines = list(self.lines)
            code, stopped, running = self.code, self.stopped, self.running()
            shape, kind, prompt, info, seq = self.shape, self.kind, self.prompt, dict(self.prompt_info), self.prompt_seq
        res = summarize(lines, code, stopped, running, kind)
        res['shape'] = shape
        res['prompt'] = prompt
        res['prompt_info'] = info
        res['prompt_seq'] = seq
        res['log'] = lines[since:]
        res['next'] = len(lines)
        return res


# ---------------------------------------------------------
# Robot status (driver up? setup check ok?) and shape plans, both cached
# ---------------------------------------------------------
class Probe(object):
    def __init__(self):
        self.cache = {}
        self.lock = threading.Lock()

    def cached(self, key, ttl, fn):
        with self.lock:
            hit = self.cache.get(key)
            if hit and time.time() - hit[0] < ttl:
                return hit[1]
        val = fn()
        with self.lock:
            self.cache[key] = (time.time(), val)
        return val

    @staticmethod
    def driver_up():
        try:
            out = subprocess.run(['rosservice', 'list'], capture_output=True, text=True, timeout=4).stdout
            return 'CurrentAngle' in out
        except (OSError, subprocess.TimeoutExpired):
            return False

    @staticmethod
    def setup_check():
        # Never read the arm while a run is going or starting: two readers on the driver's serial port made the
        # run's own CurrentAngle call fail. ARM_LOCK is also held while a run is started (see the POST handlers),
        # so a check that is already in flight finishes first and no new one starts after.
        with ARM_LOCK:
            if JOB.running():
                return {'ok': True, 'problems': [], 'busy': True, 'checks': {'gripped': True, 'probed': True, 'holding': True}}
            return Probe._read_setup_status()

    check_proc = None       # the setup_status.py child that is running now, so a start can cut it short

    @staticmethod
    def _read_setup_status():
        try:
            p = Probe.check_proc = subprocess.Popen([sys.executable, os.path.join(REPO, 'arm', 'setup_status.py')],
                                                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, cwd=REPO)
            try:
                out, _ = p.communicate(timeout=15)
            except subprocess.TimeoutExpired:
                p.kill()
                p.communicate()
                raise
            return json.loads(out.strip().splitlines()[-1])
        except (OSError, subprocess.TimeoutExpired, ValueError, IndexError):
            return {'ok': False, 'problems': ['could not read the arm'],
                    'checks': {'gripped': False, 'probed': False, 'holding': False}}

    @staticmethod
    def cancel_check():
        """A run or the setup is about to start: drop an arm check that is in flight instead of waiting for it."""
        p = Probe.check_proc
        if p is not None and p.poll() is None:
            p.kill()

    @staticmethod
    def plan(shape, text=None):
        try:
            what = ['--text', text] if text is not None else [shape]
            r = subprocess.run([sys.executable, '-I', os.path.join(REPO, 'src', 'dot_shape.py')] + what + ['--dry-run'],
                               capture_output=True, text=True, timeout=15, cwd=REPO)
            return parse_plan(r.stdout)
        except (OSError, subprocess.TimeoutExpired):
            return {}


JOB = Job()
PROBE = Probe()
ARM_LOCK = threading.Lock()
EXTRA_HOSTS = []


def status():
    snap = JOB.snapshot(since=10 ** 9)
    driver = PROBE.cached('driver', 3.0, PROBE.driver_up)
    if snap['state'] == 'running':
        setup = {'ok': True, 'problems': [], 'busy': True,      # do not talk to the arm while it draws
                 'checks': {'gripped': True, 'probed': True, 'holding': True}}
    elif driver:
        setup = PROBE.cached('setup', 4.0, PROBE.setup_check)
    else:
        setup = {'ok': False, 'problems': ['the robot driver is not running'],
                 'checks': {'gripped': False, 'probed': False, 'holding': False}}
    return {'driver': driver, 'setup': setup, 'job': {k: v for k, v in snap.items() if k not in ('log', 'next')},
            'shapes': SHAPES}


# ---------------------------------------------------------
# HTTP
# ---------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    server_version = 'ShapeUI'

    def log_message(self, fmt, *args):      # keep the terminal quiet
        pass

    def _send(self, code, body, ctype='application/json'):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        try:
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass        # the browser closed the connection (reload, tab closed); nothing to do

    def _guard(self):
        if not host_ok(self.headers.get('Host'), EXTRA_HOSTS) or not origin_ok(self.headers.get('Origin'), EXTRA_HOSTS):
            self._send(403, {'error': 'forbidden host'})
            return False
        return True

    def do_GET(self):
        if not self._guard():
            return
        u = urlparse(self.path)
        if u.path in ('/', '/index.html'):
            with open(os.path.join(HERE, 'index.html'), 'rb') as f:
                self._send(200, f.read(), 'text/html; charset=utf-8')
        elif u.path == '/api/status':
            self._send(200, status())
        elif u.path == '/api/job':
            since = int(parse_qs(u.query).get('since', ['0'])[0] or 0)
            self._send(200, JOB.snapshot(since))
        elif u.path == '/api/plan':
            q = parse_qs(u.query)
            if 'text' in q:
                try:
                    word = letters.clean_word(q['text'][0])
                except ValueError as e:
                    self._send(400, {'error': str(e)})
                    return
                self._send(200, PROBE.cached('plan-text-' + word, 3600.0, lambda: PROBE.plan(None, word)))
                return
            shape = q.get('shape', [''])[0]
            if shape not in ALLOWED:
                self._send(404, {'error': 'unknown shape'})
            else:
                self._send(200, PROBE.cached('plan-' + shape, 3600.0, lambda: PROBE.plan(shape)))
        else:
            self._send(404, {'error': 'not found'})

    def do_POST(self):
        if not self._guard():
            return
        if not (self.headers.get('Content-Type') or '').startswith('application/json'):
            self._send(415, {'error': 'JSON only'})
            return
        try:
            n = min(int(self.headers.get('Content-Length') or 0), 4096)
            body = json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            self._send(400, {'error': 'bad JSON'})
            return
        if self.path == '/api/start':
            if body.get('confirm') is not True:
                self._send(400, {'error': 'the floor-clear confirmation is required'})
                return
            if not PROBE.cached('driver', 3.0, PROBE.driver_up):
                self._send(409, {'error': 'the robot driver is not running'})
                return
            PROBE.cancel_check()
            with ARM_LOCK:
                ok, msg = JOB.start(str(body.get('shape', '')), body.get('text') if isinstance(body.get('text'), str) else None)
            self._send(200 if ok else 409, {'ok': ok, 'error': msg})
        elif self.path == '/api/setup/start':
            if body.get('confirm') is not True:
                self._send(400, {'error': 'the floor-clear confirmation is required'})
                return
            if not PROBE.cached('driver', 3.0, PROBE.driver_up):
                self._send(409, {'error': 'the robot driver is not running'})
                return
            PROBE.cancel_check()
            with ARM_LOCK:
                ok, msg = JOB.start_setup()
            self._send(200 if ok else 409, {'ok': ok, 'error': msg})
        elif self.path == '/api/setup/input':
            ok, msg = JOB.send(str(body.get('key', '')))
            self._send(200 if ok else 409, {'ok': ok, 'error': msg})
        elif self.path == '/api/stop':
            self._send(200, {'ok': JOB.stop()})
        else:
            self._send(404, {'error': 'not found'})


def main(argv=None):
    ap = argparse.ArgumentParser(description='Web UI for drawing shapes with dots.')
    ap.add_argument('--host', default='127.0.0.1', help='address to listen on (default: this machine only)')
    ap.add_argument('--port', type=int, default=8000)
    a = ap.parse_args(argv)
    if a.host not in ('127.0.0.1', 'localhost', '::1'):
        EXTRA_HOSTS.append(a.host)
        print('WARNING: listening on %s: anyone on the network who can reach this port can start the robot.' % a.host)
    srv = ThreadingHTTPServer((a.host, a.port), Handler)
    print('Shape UI on http://%s:%d  (Ctrl-C to quit)' % (a.host, a.port))
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        JOB.stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
