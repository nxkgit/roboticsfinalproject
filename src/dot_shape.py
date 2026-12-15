#!/usr/bin/env python3
# ---------------------------------------------------------
# Name:   Michael Leonhard
# Course: CSIS-370 Robotics, Dr. Liu
# Final Project - Dot drawing
#
# dot_shape.py
# Draws a shape from shapes/*.yaml as a trail of marker dots on the floor:
# drive to a pose, stop, let the arm drop one dot at its fixed spot ahead of the
# base, drive to the next pose. Corners are in-place turns (a square turns 90
# degrees three times). The planning is in dot_plan.py (tested without ROS).
#
#   python3 src/dot_shape.py square --dry-run              # plan only, no ROS, nothing moves
#   python3 src/dot_shape.py square --no-arm --yes         # drive the base, no marker (sim or dry floor test)
#   python3 src/dot_shape.py square                        # the real thing: base + arm (asks for YES)
#
# Needs for the real run: the robot bringup (driver_node, /odom, /cmd_vel), the marker
# already gripped and probed (`arm/marker_dot.py all` writes ~/.marker_dot_calib.json).
#
# Safety: base speed capped at 0.15 m/s and 0.6 rad/s, odometry watchdog, per-move
# timeout, a limit on how far the robot may stray from the plan, zero Twist on every
# exit path, YES prompt before anything moves. Ctrl-C stops the base.
# Exit codes: 0 done / dry run, 1 refused or bad input, 2 aborted.
# ---------------------------------------------------------
import argparse
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'arm'))
import dot_plan as dp  # noqa: E402
import shape_geometry as sg  # noqa: E402
import letters  # noqa: E402

SHAPES_DIR = os.path.normpath(os.path.join(HERE, '..', 'shapes'))
MAX_LINEAR, MAX_ANGULAR = 0.15, 0.6      # hard caps, whatever the arguments say
POS_TOL, YAW_TOL = 0.015, 0.03           # m, rad: how close counts as "there"
SETTLE = 0.3                             # s of zero command before each dot (was 1.0)
ODOM_TIMEOUT = 0.5                       # s: abort if odometry is older than this
RATE = 20.0
PROBED_SLACK = 0.006                      # m: marker-length margin once the probe measured it (setup uses 0.02)
STRAY_LIMIT = 0.25                       # m: abort if the robot is this far from the planned path


class AbortRun(Exception):
    pass


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description='Draw a shape as dots: drive, stop, drop a dot, repeat.')
    ap.add_argument('shape', nargs='?', default='square', help='name in shapes/ or a YAML path (default square)')
    ap.add_argument('--text', default=None, metavar='WORD',
                    help='draw a word instead of a shape: A-Z only, up to %d letters (see letters.py)' % letters.MAX_CHARS)
    ap.add_argument('--size', type=float, default=None,
                    help='longest side of the shape in metres (default: the shape file\'s dot_size, else 0.30)')
    ap.add_argument('--spacing', type=float, default=None,
                    help='distance between dots along the shape (m) (default: the shape file\'s dot_spacing, else 0.10)')
    ap.add_argument('--dot-ahead', type=float, default=None,
                    help='how far ahead of the base the arm drops the dot (m); default: the arm spot for the saved pen offset')
    ap.add_argument('--robot-radius', type=float, default=0.15, help='half the chassis diagonal (m), for the floor area estimate')
    ap.add_argument('--speed', type=float, default=0.15, help='base speed m/s (capped at %.2f)' % MAX_LINEAR)
    ap.add_argument('--turn', type=float, default=0.6, help='turn rate rad/s (capped at %.1f)' % MAX_ANGULAR)
    ap.add_argument('--dry-run', action='store_true', help='print the plan and exit; no ROS, nothing moves')
    ap.add_argument('--no-arm', action='store_true', help='drive the base only; the arm does nothing')
    ap.add_argument('--yes', action='store_true', help='skip the YES prompt (simulation only)')
    ap.add_argument('--only', type=int, default=None, help='stop after this many dots (for a short first test)')
    ap.add_argument('--odom-topic', default='/odom')
    ap.add_argument('--cmd-vel-topic', default='/cmd_vel')
    # passed to the arm routines
    ap.add_argument('--pen-offset', type=float, default=None, help='marker offset (m); default: saved by the probe')
    ap.add_argument('--hover', type=float, default=0.022,
                    help='marker height above the floor between dots (m); the arm rests ~6 mm below the commanded height '
                         '(servo sag), so 0.015 fails the clearance check')
    ap.add_argument('--descent-speed', type=float, default=0.02, help='marker lowering/raising speed m/s (capped at 0.02)')
    ap.add_argument('--press', type=float, default=7.0, help='mm past the probed touch point (1 and 3 mm missed, 6 mm still missed some, 9 mm is too deep)')
    ap.add_argument('--back-off', type=float, default=0.30,
                    help='after the last dot, back the robot up this far (m, default 0.30 = about a foot) so it no longer covers the drawing; 0 = stay')
    ap.add_argument('--dwell', type=float, default=0.5, help='seconds the marker rests on the floor')
    a = ap.parse_args(argv)
    a.speed = max(0.01, min(a.speed, MAX_LINEAR))
    a.turn = max(0.05, min(a.turn, MAX_ANGULAR))
    return a


def arm_args(a):
    import marker_dot as md
    return md.parse_args(['dot', '--pen-offset', '%.5f' % a.pen_offset, '--hover', str(a.hover), '--press', str(a.press),
                          '--dwell', str(a.dwell), '--descent-speed', str(a.descent_speed), '--yes'])


def resolve_geometry(a):
    """Fill in a.pen_offset and a.dot_ahead from the saved calibration if not given. Returns (ok, message)."""
    import marker_dot as md
    d = md.load_calib()
    if a.pen_offset is None:
        a.pen_offset = d.get('pen_offset')
    if a.dot_ahead is None:
        if a.pen_offset is None:
            return False, ('no --dot-ahead and no saved pen offset: run `python3 arm/marker_dot.py all` first, '
                           'or pass --dot-ahead (and --pen-offset for the arm)')
        x, el, a.spot_from_probe = md.calibrated_spot(arm_args(a), a.pen_offset)
        a.dot_ahead, a.elevation = x, el
    if not a.no_arm and not a.dry_run:
        if a.pen_offset is None:
            return False, 'the arm needs a pen offset: run `python3 arm/marker_dot.py all` (or pass --pen-offset)'
        if 'grip' not in d:
            return False, 'no saved grip: run `python3 arm/marker_dot.py all` so the marker is gripped and probed first'
    return True, ''


def plan_text(plan, a):
    poses = plan.poses
    est = dp.estimate_seconds(poses, a.speed, a.turn,
                              dp.dot_seconds(a.hover, a.press, min(a.descent_speed, 0.02), a.dwell) if not a.no_arm else 0.0,
                              settle=SETTLE)
    fb = dp.footprint_box(poses, a.robot_radius)
    db = dp.dot_box(plan.dots)
    moves = dp.path_moves(poses)
    lines = ['shape %s, size %.2f m, %d dots %.2f m apart, dots %.3f m ahead of the base%s'
             % (a.shape, a.size, len(plan.dots), a.spacing, plan.dot_ahead, ', closed' if plan.closed else ''),
             'floor the robot body needs: %.2f x %.2f m (x %.2f..%.2f, y %.2f..%.2f, robot start at 0, 0, facing +x)'
             % (fb[2] - fb[0], fb[3] - fb[1], fb[0], fb[2], fb[1], fb[3]),
             'dots cover %.2f x %.2f m; base speed %.2f m/s, turns %.2f rad/s; about %.0f s'
             % (db[2] - db[0], db[3] - db[1], a.speed, a.turn, est),
             '', ' #  side  dot (x, y)        heading   robot pose (x, y, yaw)      turn   move']
    for i, (d, p, (turn, dist)) in enumerate(zip(plan.dots, poses, moves)):
        lines.append('%2d  %d     (%+.3f, %+.3f)   %+6.1f   (%+.3f, %+.3f, %+6.1f)   %+5.0f  %.3f'
                     % (i + 1, d.side, d.x, d.y, math.degrees(d.heading), p.x, p.y, math.degrees(p.yaw),
                        math.degrees(turn), dist))
    return '\n'.join(lines)


# ---------------------------------------------------------
# Base control (ROS imported lazily)
# ---------------------------------------------------------
class Base(object):
    def __init__(self, odom_topic, cmd_topic, speed, turn):
        import rospy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        self.rospy, self.Twist = rospy, Twist
        if not rospy.core.is_initialized():
            rospy.init_node('dot_shape', anonymous=True)
        self.speed, self.turn = speed, turn
        self.pose, self.stamp = None, None
        rospy.Subscriber(odom_topic, Odometry, self._on_odom, queue_size=1)
        self.pub = rospy.Publisher(cmd_topic, Twist, queue_size=1)
        rospy.on_shutdown(self.stop)
        t0 = time.time()
        while self.pose is None:
            if time.time() - t0 > 5.0:
                raise AbortRun('no odometry on %s after 5 s' % odom_topic)
            time.sleep(0.05)

    def _on_odom(self, msg):
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        self.pose = (p.x, p.y, sg.yaw_from_quaternion(q.x, q.y, q.z, q.w))
        self.stamp = time.time()

    def get(self):
        if self.pose is None or time.time() - self.stamp > ODOM_TIMEOUT:
            self.stop()
            raise AbortRun('odometry is stale (> %.1f s)' % ODOM_TIMEOUT)
        return self.pose

    def send(self, vx, vy, wz):
        v = math.hypot(vx, vy)
        if v > MAX_LINEAR:
            vx, vy = vx * MAX_LINEAR / v, vy * MAX_LINEAR / v
        m = self.Twist()
        m.linear.x, m.linear.y = vx, vy
        m.angular.z = max(-MAX_ANGULAR, min(MAX_ANGULAR, wz))
        self.pub.publish(m)

    def stop(self):
        try:
            self.pub.publish(self.Twist())
        except Exception:  # noqa: BLE001  (shutdown path: nothing more to do)
            pass

    def hold(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.get()
            self.send(0, 0, 0)
            time.sleep(1.0 / RATE)

    def rotate_to(self, yaw):
        """Turn in place to a world yaw, then stop."""
        t0, turn = time.time(), self.turn
        err0 = abs(sg.wrap_angle(yaw - self.get()[2]))
        limit = err0 / (turn * 0.5) + 5.0
        while True:
            x, y, cur = self.get()
            if abs(sg.wrap_angle(yaw - cur)) < YAW_TOL:
                break
            if time.time() - t0 > limit:
                self.stop()
                raise AbortRun('turn timed out (error %.2f rad)' % sg.wrap_angle(yaw - cur))
            w = sg.heading_rate(yaw, cur, 1.5, turn)
            if abs(w) < 0.12:
                w = math.copysign(0.12, w)                 # deadband floor
            self.send(0, 0, w)
            time.sleep(1.0 / RATE)
        self.hold(0.2)

    def translate_to(self, x, y, yaw, stray_from=None):
        """Drive to (x, y) holding heading `yaw`, then stop."""
        t0 = time.time()
        d0 = math.hypot(x - self.get()[0], y - self.get()[1])
        limit = d0 / (self.speed * 0.4) + 5.0
        while True:
            cx, cy, cyaw = self.get()
            ex, ey = x - cx, y - cy
            if math.hypot(ex, ey) < POS_TOL:
                break
            if time.time() - t0 > limit:
                self.stop()
                raise AbortRun('move timed out (%.3f m short)' % math.hypot(ex, ey))
            if stray_from is not None and math.hypot(cx - stray_from[0], cy - stray_from[1]) > STRAY_LIMIT + d0:
                self.stop()
                raise AbortRun('robot strayed %.2f m from where it should be' % math.hypot(cx - stray_from[0], cy - stray_from[1]))
            vx, vy = sg.body_velocity(ex, ey, cyaw, 1.5, self.speed, 0.03, POS_TOL)
            self.send(vx, vy, sg.heading_rate(yaw, cyaw, 2.0, self.turn))
            time.sleep(1.0 / RATE)
        self.hold(0.2)


def run(a, plan):
    from marker_dot import Arm, drop_dot, go_hover, calibrated_spot, preflight  # noqa: F401  (arm import is cheap; Arm made below)
    arm = spot = q_hover = ma = None
    if not a.no_arm:
        # Setup check first: nothing (base or arm) moves unless the marker was gripped and probed
        # recently and the gripper still reports holding it.
        ma = arm_args(a)
        arm = Arm(ma.joint_speed, ma.descent_speed)
        problems = preflight(arm)
        if problems:
            raise AbortRun('marker setup check failed, nothing moved:\n  - %s\n'
                           'run `python3 arm/marker_dot.py all --pen-offset 0.09 --hover 0.04` first'
                           % '\n  - '.join(problems))
        print('setup check OK: marker gripped and probed, gripper still holding it')
    base = Base(a.odom_topic, a.cmd_vel_topic, a.speed, a.turn)
    odom0 = base.get()
    print('start pose in odom: x %.3f y %.3f yaw %.1f deg' % (odom0[0], odom0[1], math.degrees(odom0[2])))
    if arm is not None:
        sx, sel, from_probe = calibrated_spot(ma, a.pen_offset)
        spot = (sx, sel)
        print('dot spot: x %.3f m, marker %.0f deg (%s)' % (sx, -math.degrees(sel),
              'the spot the probe measured the floor at' if from_probe else 'NOT the probe spot: re-run the setup'))
        q_hover = go_hover(ma, arm, a.pen_offset, spot, slack=PROBED_SLACK)
    n = len(plan.dots) if a.only is None else min(a.only, len(plan.dots))
    actual = []
    prev = dp.Pose(0.0, 0.0, 0.0)
    try:
        for i in range(n):
            target = dp.to_odom(plan.poses[i], odom0)
            turn = sg.wrap_angle(plan.poses[i].yaw - prev.yaw)
            print('dot %2d/%d: turn %+4.0f deg, move %.3f m' % (i + 1, n, math.degrees(turn),
                                                               math.hypot(plan.poses[i].x - prev.x, plan.poses[i].y - prev.y)))
            if abs(turn) > YAW_TOL:
                base.rotate_to(target.yaw)
            base.translate_to(target.x, target.y, target.yaw, stray_from=(target.x, target.y))
            base.hold(SETTLE)
            cx, cy, cyaw = base.get()
            dx, dy = dp.dot_world(dp.Pose(cx, cy, cyaw), plan.dot_ahead)
            if arm is not None:
                drop_dot(ma, arm, spot[0], spot[1], a.pen_offset, q_hover, 'dot %d' % (i + 1))
            planned = dp.dot_world(target, plan.dot_ahead)
            actual.append((i, math.hypot(dx - planned[0], dy - planned[1])))
            prev = plan.poses[i]
        if a.back_off > 0:
            # marker is still raised (drop_dot returns to hover): reverse along the heading, away from the drawing
            d = min(a.back_off, 0.5)
            cx, cy, cyaw = base.get()
            print('backing up %.0f cm so the robot is off the drawing' % (d * 100))
            base.translate_to(cx - d * math.cos(cyaw), cy - d * math.sin(cyaw), cyaw)
    finally:
        base.stop()
    errs = [e for _, e in actual]
    print('\nfinished %d dot(s). Dot position error from odometry (m): mean %.3f, max %.3f'
          % (len(errs), sum(errs) / len(errs), max(errs)))
    return 0


def main(argv=None):
    a = parse_args(argv)
    try:
        if a.text is not None:
            spec = letters.word_spec(a.text)
            a.shape = 'word ' + spec['name'][len('text-'):]
        else:
            spec = sg.load_shape(a.shape, SHAPES_DIR)
    except Exception as e:  # noqa: BLE001
        print('cannot load %s: %s' % (('word ' + repr(a.text)) if a.text is not None else 'shape ' + a.shape, e))
        return 1
    a.size = a.size if a.size is not None else float(spec.get('dot_size', 0.30))
    a.spacing = a.spacing if a.spacing is not None else float(spec.get('dot_spacing', 0.10))
    ok, msg = resolve_geometry(a)
    if not ok:
        if a.dry_run and a.dot_ahead is None:
            a.dot_ahead = 0.29
            print('note: %s\n      using --dot-ahead 0.29 for this dry run\n' % msg)
        else:
            print(msg)
            return 1
    try:
        plan = dp.plan_dots(spec, a.size, a.spacing, a.dot_ahead)
    except ValueError as e:
        print('refused:', e)
        return 1
    print(plan_text(plan, a))
    if a.dry_run:
        print('\ndry run: nothing moved')
        return 0
    if not a.yes:
        print('\nThis will DRIVE THE REAL BASE%s. Area clear (%.2f m ahead of the robot and the box above), '
              'hand near the power switch.' % ('' if a.no_arm else ' and move the arm', a.dot_ahead + a.size))
        if input('Type YES to start: ').strip() != 'YES':
            print('not confirmed, exiting')
            return 1
    try:
        return run(a, plan)
    except AbortRun as e:
        print('ABORTED:', e)
        return 2
    except KeyboardInterrupt:
        print('\ninterrupted: base stopped')
        return 130
    except Exception as e:  # noqa: BLE001  (arm PlanError / RuntimeError etc.)
        print('STOPPED: %s' % e)
        return 2


if __name__ == '__main__':
    sys.exit(main())
