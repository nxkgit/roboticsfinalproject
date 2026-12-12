#!/usr/bin/env python3
# ---------------------------------------------------------
# Name:   Michael Leonhard
# Course: CSIS-370 Robotics, Dr. Liu
# Final Project - Arm marker dots
#
# marker_dot.py
# End-to-end test: grip a dry-erase marker, lower it to the floor, leave a dot.
# The base stops at each point of a shape; the arm drops one dot at the same spot
# ahead of the base every time (the 5-DOF arm only reaches a thin band of floor).
#
# Talks to the Yahboom driver directly (topic TargetAngle, service CurrentAngle),
# NOT through MoveIt, so every move is a small interpolated step and every
# segment is checked against the servos' real read-back.
#
#   python3 arm/marker_dot.py spot  --pen-offset 0.06            # offline: where can a dot go
#   python3 arm/marker_dot.py grip                               # open, hand over marker, close
#   python3 arm/marker_dot.py probe --pen-offset 0.06            # lower by hand until it touches
#   python3 arm/marker_dot.py dot   --pen-offset <measured>      # hover -> floor -> dot -> lift
#   python3 arm/marker_dot.py lift  --pen-offset 0.09            # raise the marker straight up
#   python3 arm/marker_dot.py all   --pen-offset 0.09 --hover 0.04  # grip, lift, probe, dot in one go
#
# Every stage that moves the arm asks for YES first. Ctrl-C stops sending moves and
# leaves the arm where it is. Needs the robot bringup (driver_node) running.
# ---------------------------------------------------------
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import marker_geometry as mg  # noqa: E402

CALIB = os.path.expanduser('~/.marker_dot_calib.json')
READBACK_TOL = 8.0      # deg: abort if a servo is this far from its command
PRESENT = (0.20, 0.0, 0.12)   # fingertip point where the marker is handed over


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description='Grip a marker, lower it to the floor, leave a dot.')
    ap.add_argument('stage', choices=('spot', 'grip', 'probe', 'dot', 'all', 'lift'))
    ap.add_argument('--pen-offset', type=float, default=None,
                    help='marker tip past arm_link5 along the gripper axis (m); probe measures the true value')
    ap.add_argument('--floor-z', type=float, default=0.0, help='floor height in base_footprint (m)')
    ap.add_argument('--hover', type=float, default=0.03, help='travel height above the floor (m)')
    ap.add_argument('--x', type=float, default=None, help='dot distance ahead of base_footprint (m); default: best spot')
    ap.add_argument('--elevation', type=float, default=None,
                    help='marker angle below horizontal, degrees (90 = vertical); default: best spot')
    ap.add_argument('--count', type=int, default=1, help='dots to leave in the dot stage')
    ap.add_argument('--dwell', type=float, default=2.0, help='seconds the marker rests on the floor')
    ap.add_argument('--press', type=float, default=7.0, help='mm to push past the probed touch point; 1 and 3 mm left no mark, 6 mm still missed some dots, 9 mm is too deep for the marker')
    ap.add_argument('--grip-open', type=float, default=30.0, help='gripper servo angle when open (30-180)')
    ap.add_argument('--grip-closed', type=float, default=180.0, help='gripper servo angle limit when closing')
    ap.add_argument('--grip-start', type=float, default=125.0,
                    help='gripper angle to close to straight away once the marker is in (default 125; 0 = step up from open)')
    ap.add_argument('--grip-step', type=float, default=10.0, help='degrees the gripper closes per Enter (default 10)')
    ap.add_argument('--probe-step', type=float, default=4.0, help='mm the probe lowers per Enter (default 4; 2 or 4)')
    ap.add_argument('--joint-speed', type=float, default=20.0, help='deg/s for free moves (capped at 30)')
    ap.add_argument('--descent-speed', type=float, default=0.01, help='m/s for vertical moves (capped at 0.02)')
    ap.add_argument('--yes', action='store_true', help='skip the YES prompt (unattended; use with care)')
    a = ap.parse_args(argv)
    a.joint_speed = min(a.joint_speed, 30.0)
    a.descent_speed = min(a.descent_speed, 0.02)
    a.grip_step = max(1.0, min(15.0, a.grip_step))
    a.grip_start = None if a.grip_start <= 0 else max(mg.GRIP_MIN, min(mg.GRIP_MAX, a.grip_start))
    a.probe_step = 2.0 if a.probe_step < 3.0 else 4.0
    a.grip_open = max(mg.GRIP_MIN, min(mg.GRIP_MAX, a.grip_open))
    a.grip_closed = max(mg.GRIP_MIN, min(mg.GRIP_MAX, a.grip_closed))
    if a.stage in ('probe', 'dot', 'all', 'lift') and a.pen_offset is None and not (a.stage == 'dot' and os.path.exists(CALIB)):
        ap.error('--pen-offset is required (there is no safe default); run `grip` first, then measure or probe')
    if a.stage == 'spot' and a.pen_offset is None:
        ap.error('--pen-offset is required')
    return a


def load_calib():
    try:
        with open(CALIB) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_calib(d):
    with open(CALIB, 'w') as f:
        json.dump(d, f)


def preflight(arm, max_age_h=None):
    """Refuse to continue unless grip + probe were done recently and the marker is still held.
    Call before any shape script moves anything. Returns the list of problems (empty = OK)."""
    kw = {} if max_age_h is None else {'max_age_h': max_age_h}
    try:
        grip_now = arm.read()[5]
    except RuntimeError:
        grip_now = None
    return mg.setup_problems(load_calib(), time.time(), grip_now, **kw)


def preflight_checks(arm):
    """(checks, problems): the grip / probe / still-holding booleans and the reasons, for the web UI."""
    try:
        grip_now = arm.read()[5]
    except RuntimeError:
        grip_now = None
    calib, now = load_calib(), time.time()
    return mg.setup_checks(calib, now, grip_now), mg.setup_problems(calib, now, grip_now)


def calibrated_spot(a, pen_offset):
    """(x, elevation_rad, from_probe): the spot the probe measured the floor at, when the saved one is still reachable
    at this run's hover; otherwise the best spot. Drawing exactly where the floor was measured keeps the arm model's
    small pose-dependent errors out of the result (a spot 3 cm / 5 degrees away can be 1-2 mm off the floor)."""
    d = load_calib()
    if 'x' in d and 'elevation' in d:
        x, el = float(d['x']), float(d['elevation'])
        try:
            if mg.spot_ok(x, 0.0, a.floor_z, a.hover, pen_offset, el):
                return x, el, True
        except (mg.PlanError, ValueError):
            pass
    x, el = choose_spot(a, pen_offset)
    return x, el, False


def choose_spot(a, pen_offset):
    """(x, elevation_rad) for the dot; refuses if the floor is out of reach."""
    el = math.radians(-abs(a.elevation)) if a.elevation is not None else None
    if a.x is not None and el is not None:
        spot = (a.x, el)
    else:
        found = mg.find_spot(pen_offset, a.floor_z, a.hover)
        if not found:
            raise mg.PlanError('no reachable floor spot for pen offset %.3f m' % pen_offset)
        spot = (a.x if a.x is not None else found[0], el if el is not None else found[1])
    ok = mg.spot_ok(spot[0], 0.0, a.floor_z, a.hover, pen_offset, spot[1])
    if not ok:
        raise mg.PlanError('spot x=%.3f el=%.0f deg is not reachable with margin (try `spot` for the band)'
                           % (spot[0], math.degrees(spot[1])))
    return spot


# ---------------------------------------------------------
# Arm I/O (ROS imported lazily so the geometry tests need no ROS)
# ---------------------------------------------------------
class Arm(object):
    def __init__(self, joint_speed, descent_speed):
        import rospy
        from yahboomcar_msgs.msg import ArmJoint
        from yahboomcar_msgs.srv import RobotArmArray
        self.rospy, self.ArmJoint = rospy, ArmJoint
        if not rospy.core.is_initialized():
            rospy.init_node('marker_dot', anonymous=True)
        self.pub = rospy.Publisher('TargetAngle', ArmJoint, queue_size=10)
        rospy.wait_for_service('CurrentAngle', timeout=5)
        self.srv = rospy.ServiceProxy('CurrentAngle', RobotArmArray)
        self.joint_speed, self.descent_speed = joint_speed, descent_speed
        time.sleep(0.5)
        self.cmd = self.read()

    def read(self):
        # A servo that does not answer on the serial bus reads -1. The wrist servo often needs a moment
        # after a move, so retry for about 3 s (20 x 0.15 s); a servo that stays dead still stops the run.
        return mg.read_valid(self._read_once, tries=20, wait=0.15)

    def _read_once(self):
        try:
            return [float(v) for v in self.srv('').angles]
        except self.rospy.ServiceException:      # the driver did not answer this time: count it as a failed read
            return []

    def send(self, servo6, dt):
        m = self.ArmJoint()
        m.joints = [float(v) for v in servo6]
        m.run_time = int(max(dt, 0.05) * 1000)
        self.pub.publish(m)
        self.cmd = list(servo6)

    def verify(self, label):
        got = self.read()
        err = max(abs(g - c) for g, c in zip(got[:5], self.cmd[:5]))
        print('   %-22s servo error max %.1f deg' % (label, err))
        if err > READBACK_TOL:
            raise RuntimeError('%s: servo read-back %.1f deg off command (>%.0f): stopping'
                               % (label, err, READBACK_TOL))

    def move(self, target6, deg_s=None, label='move'):
        """Interpolate in 2-degree steps to target6 (6 servo angles)."""
        speed = deg_s or self.joint_speed
        steps = mg.joint_moves(self.cmd, target6, 2.0)
        mg.check_servo_path(steps)
        dt = 2.0 / speed
        for s in steps:
            self.send(s, dt * 1.2)
            time.sleep(dt)
        time.sleep(0.2)
        self.verify(label)

    def follow(self, qs, grip, dt, label='path'):
        """Follow solved joint angles (rad) at `dt` seconds per point, gripper held at `grip`."""
        steps = [mg.q_to_servo(q) + [grip] for q in qs]
        mg.check_servo_path(steps)
        for s in steps:
            self.send(s, dt * 1.5)
            time.sleep(dt)
        time.sleep(0.3)
        self.verify(label)


def confirm(a, text):
    if a.yes:
        return
    print('\n' + text)
    if input('Type YES to continue: ').strip() != 'YES':
        print('not confirmed, exiting')
        sys.exit(1)


# ---------------------------------------------------------
# Stages
# ---------------------------------------------------------
def stage_spot(a):
    print('pen offset %.3f m, floor z %.3f, hover %.3f' % (a.pen_offset, a.floor_z, a.hover))
    found = mg.find_spot(a.pen_offset, a.floor_z, a.hover)
    if not found:
        print('NO reachable floor spot: the marker is too long/short for this arm.')
        return 1
    x, el, lo, hi = found
    print('best spot: x = %.3f m ahead of base_footprint, marker %.0f deg below horizontal' % (x, -math.degrees(el)))
    print('reachable band at that angle: x %.3f .. %.3f m (%.0f mm deep)' % (lo, hi, (hi - lo) * 1000))
    q = mg.solve_el((x, 0.0, a.floor_z), a.pen_offset, el)
    print('servo angles at the floor:', ['%.1f' % v for v in mg.q_to_servo(q)])
    return 0


def stage_grip(a, arm):
    qp = mg.solve_el(PRESENT, 0.0, mg.PEN_DOWN)
    confirm(a, 'GRIP: the arm will move to the hand-over pose (fingertips %.2f m ahead, %.2f m up, pointing down)\n'
               'and open the gripper to servo %.0f. Keep hands clear until it stops.' % (PRESENT[0], PRESENT[2], a.grip_open))
    arm.move(mg.q_to_servo(qp) + [arm.cmd[5]], label='to hand-over pose')
    arm.move(arm.cmd[:5] + [a.grip_open], deg_s=15.0, label='open gripper')
    print('\nPut the marker between the open fingers, pointing DOWN, tip sticking out past the fingertips')
    print('(about 2 cm or more, so the gripper never touches the floor).')
    input('Press Enter when the marker is in place and you are holding it: ')
    angle = arm.cmd[5]
    sign = 1.0 if a.grip_closed >= a.grip_open else -1.0
    cur = a.grip_step                  # degrees for the next close: the big step, or 5 after answering 5
    step = sign * cur
    ask_first = False
    start = a.grip_start
    if start is not None and ((step > 0 and angle < start <= a.grip_closed) or (step < 0 and angle > start >= a.grip_closed)):
        # the gripper has never touched the marker below this angle: close to it in one move, then ask
        arm.move(arm.cmd[:5] + [start], deg_s=15.0, label='close to %.0f' % start)
        angle, ask_first = start, True
    while True:
        step = sign * cur
        if not ask_first:
            angle = angle + step
            if (step > 0 and angle > a.grip_closed) or (step < 0 and angle < a.grip_closed):
                print('reached the --grip-closed limit (%.0f); stopping there' % a.grip_closed)
                break
            arm.move(arm.cmd[:5] + [angle], deg_s=15.0, label='gripper %.0f' % angle)
        ask_first = False
        ans = input('   Enter = close %.0f deg, 5 = close 5 deg, d = marker is held firmly, o = reopen: ' % a.grip_step).strip().lower()
        cur = 5.0 if ans == '5' else a.grip_step
        if ans == 'd':
            break
        if ans == 'o':
            arm.move(arm.cmd[:5] + [a.grip_open], deg_s=15.0, label='reopen')
            print('reopened; re-seat the marker and run grip again')
            return 1
    print('\nGripped at servo %.0f. Gently tug the marker: it must not slip or rotate.' % arm.cmd[5])
    d = load_calib()
    d['grip'] = arm.cmd[5]
    d['grip_read'] = arm.read()[5]       # what the servo really reports while holding the marker
    d['grip_time'] = time.time()
    save_calib(d)
    return 0


def go_hover(a, arm, pen_offset, spot, slack=0.02):
    """Move to the hover point above the dot spot, after checking with forward kinematics that the
    straight joint-space path keeps the marker tip off the floor (assuming it may be 2 cm longer)."""
    x, el = spot
    q = mg.solve_el((x, 0.0, a.floor_z + a.hover), pen_offset, el)
    target = mg.q_to_servo(q) + [arm.cmd[5]]
    low = mg.check_clearance(arm.cmd, target, pen_offset, a.floor_z, slack=slack)
    print('   path clearance: tip stays >= %.0f mm above the floor (with %.0f mm margin)' % (low * 1000, slack * 1000))
    arm.move(target, label='to hover')
    return q


def stage_lift(a, arm):
    """Raise the marker straight up from wherever the arm is (recovery after a stopped probe)."""
    import arm_geometry as ag
    q = mg.servo_to_q(arm.cmd)
    t, _ = ag.tip(q, a.pen_offset)
    el = ag.pen_elevation(q)
    print('marker tip is at model z=%.3f m (x=%.3f); raising it up to +%.0f mm' % (t[2], t[0], a.hover * 1000 + 20))
    confirm(a, 'LIFT: the marker goes straight UP in 2 mm steps at %.0f mm/s. Nothing else moves.' % (a.descent_speed * 1000))
    z, n = t[2], 0
    try:
        while z < t[2] + a.hover + 0.02:
            qs = mg.vertical_path(t[0], t[1], z, z + 0.002, a.pen_offset, q, step=0.002, elevation=el)
            arm.follow(qs, arm.cmd[5], 0.002 / a.descent_speed, label='up z=%.3f' % (z + 0.002))
            q, z, n = qs[-1], z + 0.002, n + 1
    except mg.PlanError as e:
        print('cannot go higher: %s' % e)
    print('raised %.0f mm (model z=%.3f m)' % (n * 2.0, z))
    return 0


def stage_probe(a, arm):
    spot = choose_spot(a, a.pen_offset)
    x, el = spot
    confirm(a, 'PROBE: the arm moves over the floor spot (x=%.3f m ahead, marker %.0f deg), then lowers in %.0f mm steps\n'
               'at the end. You say when the marker touches. Floor under it clear, hand near the power switch.'
            % (x, -math.degrees(el), a.probe_step))
    q = go_hover(a, arm, a.pen_offset, spot)
    z = a.floor_z + a.hover
    grip = arm.cmd[5]
    contact = None
    z_lowest = a.floor_z - 0.06      # the model may go below the floor: the real marker is shorter than assumed
    step_mm = a.probe_step
    try:
        while z > z_lowest:
            z_next = z - step_mm / 1000.0
            qs = mg.vertical_path(x, 0.0, z, z_next, a.pen_offset, q, step=0.002, elevation=el)
            arm.follow(qs, grip, 0.002 / a.descent_speed, label='z=%.3f' % z_next)
            q, z = qs[-1], z_next
            ans = input('   model z=%.3f m (%+.0f mm vs floor).  Enter = down %.0f mm, 2 = down 2 mm, t = marker touches floor, '
                        'q = lift and quit: ' % (z, (z - a.floor_z) * 1000, a.probe_step)).strip().lower()
            if ans == 't':
                contact = z
                # The marker may have been pushed into the floor (a 4 or 8 mm step, or an extra jump to be sure it
                # presses). Back off 2 mm at a time until it no longer touches: the last z that still touched is the
                # contact height, whatever the push was. (Pressing more for drawing is the --press setting.)
                for _ in range(8):
                    zb = z + 0.002
                    if zb > a.floor_z + a.hover:
                        break
                    qs = mg.vertical_path(x, 0.0, z, zb, a.pen_offset, q, step=0.002, elevation=el)
                    arm.follow(qs, grip, 0.002 / a.descent_speed, label='back off 2 mm')
                    q, z = qs[-1], zb
                    again = input('   Backed off 2 mm. Does the marker still touch the floor? t = yes, Enter = no: ').strip().lower()
                    if again != 't':
                        break
                    contact = zb
                break
            if ans == 'q':
                break
            step_mm = 2.0 if ans == '2' else a.probe_step
    except (mg.PlanError, RuntimeError) as e:
        print('stopped lowering: %s' % e)
    qs = mg.vertical_path(x, 0.0, z, a.floor_z + a.hover, a.pen_offset, q, step=0.002, elevation=el)
    arm.follow(qs, grip, 0.002 / a.descent_speed, label='lift')
    if contact is None:
        print('no touch recorded; the marker is back at hover.')
        return 1
    delta = (contact - a.floor_z) / abs(math.sin(el))
    true_offset = a.pen_offset + delta
    print('\nTouched at model z=%.3f m -> true pen offset = %.3f + %.3f = %.3f m' % (contact, a.pen_offset, delta, true_offset))
    d = load_calib()
    d.update({'pen_offset': true_offset, 'x': x, 'elevation': el, 'probe_time': time.time()})
    save_calib(d)
    print('saved to', CALIB, '; re-run `spot --pen-offset %.3f` for the dot spot with the true offset.' % true_offset)
    return 0


def drop_dot(a, arm, x, el, pen_offset, q_hover, label='dot'):
    """Hover -> down to the floor (+ press) -> rest -> back to hover. The arm must already be at hover."""
    grip = arm.cmd[5]
    z_hover, z_floor = a.floor_z + a.hover, a.floor_z - a.press / 1000.0
    qd = mg.vertical_path(x, 0.0, z_hover, z_floor, pen_offset, q_hover, step=0.002, elevation=el)
    arm.follow(qd, grip, 0.002 / a.descent_speed, label='%s down' % label)
    time.sleep(a.dwell)
    qu = mg.vertical_path(x, 0.0, z_floor, z_hover, pen_offset, qd[-1], step=0.002, elevation=el)
    arm.follow(qu, grip, 0.002 / a.descent_speed, label='%s up' % label)


def stage_dot(a, arm):
    d = load_calib()
    pen_offset = a.pen_offset if a.pen_offset is not None else d.get('pen_offset')
    if pen_offset is None:
        print('no pen offset: pass --pen-offset or run probe first')
        return 1
    x, el, _ = calibrated_spot(a, pen_offset)
    spot = (x, el)
    confirm(a, 'DOT: %d dot(s) at x=%.3f m ahead of the base, marker %.0f deg, pen offset %.3f m.\n'
               'The marker goes to the floor at %.0f mm/s. Floor clear, hand near the power switch.'
            % (a.count, x, -math.degrees(el), pen_offset, a.descent_speed * 1000))
    q0 = go_hover(a, arm, pen_offset, spot)
    for i in range(a.count):
        drop_dot(a, arm, x, el, pen_offset, q0, 'dot %d' % (i + 1))
    print('done: %d dot(s)' % a.count)
    return 0


def run_all(a, arm):
    """grip -> reset height (lift) -> probe (measure the real marker offset) -> dot with that offset."""
    confirm(a, 'FULL FLOW: the arm goes to the hand-over pose and opens the gripper; you place the marker and\n'
               'close it; the marker is raised, then lowered 2 mm at a time until YOU say it touches the floor;\n'
               'then it leaves %d dot(s) (press %.0f mm, rest %.0f s). Floor clear, hand near the power switch.\n'
               'Starting pen-offset guess %.3f m (keep it a little SHORT of the real marker).'
            % (a.count, a.press, a.dwell, a.pen_offset))
    a.yes = True                      # one confirmation for the whole flow; each stage still prompts for its own input
    for name, stage in (('grip', stage_grip), ('reset height', stage_lift), ('probe', stage_probe)):
        print('\n=== %s ===' % name)
        code = stage(a, arm)
        if code:
            return code
    measured = load_calib().get('pen_offset')
    if measured is None:
        print('probe did not save a pen offset; not drawing')
        return 1
    print('\nusing measured pen offset %.3f m (guess was %.3f)' % (measured, a.pen_offset))
    a.pen_offset = measured
    print('\n=== dot ===')
    return stage_dot(a, arm)


def main(argv=None):
    a = parse_args(argv)
    if a.stage == 'spot':
        return stage_spot(a)
    arm = Arm(a.joint_speed, a.descent_speed)
    code = 0
    try:
        if a.stage == 'all':
            code = run_all(a, arm)
        elif a.stage == 'grip':
            code = stage_grip(a, arm)
        elif a.stage == 'lift':
            code = stage_lift(a, arm)
        elif a.stage == 'probe':
            code = stage_probe(a, arm)
        elif a.stage == 'dot':
            code = stage_dot(a, arm)
    except KeyboardInterrupt:
        print('\ninterrupted: leaving the arm where it is; use the lift stage to raise the marker')
        code = 130
    except (mg.PlanError, RuntimeError) as e:
        print('STOPPED:', e)
        code = 2
    return code


if __name__ == '__main__':
    sys.exit(main())
