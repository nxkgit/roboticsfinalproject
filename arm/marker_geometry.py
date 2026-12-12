#!/usr/bin/env python3
# ---------------------------------------------------------
# Name:   Michael Leonhard
# Course: CSIS-370 Robotics, Dr. Liu
# Final Project - Arm marker dots
#
# marker_geometry.py
# Pure Python (stdlib + numpy + arm_geometry, no ROS): planning for the
# "grip a dry-erase marker, lower it to the floor, leave a dot" flow.
#
# Frame: base_footprint (+x forward, +y left, +z up, origin on the floor under
# the robot centre), so the floor is z = 0 and a dot is just an (x, y) point.
# The marker is held pen-down (elevation -90 deg). `pen_offset` is how far the
# marker tip sticks out past arm_link5 along the gripper axis and MUST be
# measured with the marker gripped: there is deliberately no default.
# ---------------------------------------------------------
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_geometry as ag  # noqa: E402

PEN_DOWN = -math.pi / 2
SEED = [0.0, -0.6, -1.0, -1.54, 0.0]          # elbow branch used for pen-down poses
HOME_SERVO = [90.0, 90.0, 90.0, 90.0, 90.0]   # driver home pose (all joints at 0 rad)
GRIP_MIN, GRIP_MAX = 30.0, 180.0              # gripper servo limits (driver interp range)
MAX_JOINT_JUMP = 0.2                          # rad between neighbouring path points


# ---------------------------------------------------------
# Joint angle <-> servo angle (same mapping SimulationToMachine.py uses)
# ---------------------------------------------------------
def q_to_servo(q):
    """5 joint angles (rad) -> 5 servo angles (deg). Servo = deg(q) + 90."""
    return [math.degrees(v) + 90.0 for v in q]


def servo_to_q(servo):
    return [math.radians(v - 90.0) for v in servo[:5]]


def servo_ok(servo):
    return all(0.0 <= s <= 180.0 for s in servo[:5])


# ---------------------------------------------------------
# Single poses and vertical moves
# ---------------------------------------------------------
class PlanError(ValueError):
    pass


def solve(point, pen_offset, seed=None):
    """IK for the marker tip at `point`, marker pointing straight down."""
    r = ag.ik(point, PEN_DOWN, seed or SEED, pen_offset)
    if not r.ok:
        raise PlanError('(%.3f, %.3f, %.3f) m: %s' % (point[0], point[1], point[2], r.reason))
    return r.q


def vertical_path(x, y, z_from, z_to, pen_offset, seed, step=0.002, elevation=PEN_DOWN):
    """Joint solutions for a straight vertical move at (x, y), `step` m apart.

    Starts at z_from (exclusive) and ends at z_to. Raises PlanError on an
    unreachable point or a joint jump (elbow flip)."""
    a, b = np.array([x, y, z_from], float), np.array([x, y, z_to], float)
    out, q = [], seed
    for p in ag.segment3(a, b, step):
        qn = solve_el(p, pen_offset, elevation, q)
        if max(abs(u - v) for u, v in zip(qn, q)) > MAX_JOINT_JUMP:
            raise PlanError('joints jump near z=%.3f (elbow flip?)' % p[2])
        out.append(qn)
        q = qn
    return out


def reachable(x, y, floor_z, hover, pen_offset):
    """(ok, reason) for the hover point and the floor point of a dot."""
    try:
        qh = solve((x, y, floor_z + hover), pen_offset)
        vertical_path(x, y, floor_z + hover, floor_z, pen_offset, qh, step=0.005)
    except PlanError as e:
        return False, str(e)
    return True, ''


# ---------------------------------------------------------
# Dots along a shape
# ---------------------------------------------------------
def resample(uv, spacing):
    """Points every `spacing` m of arc length along a polyline (start and end included)."""
    pts = np.array(uv, float)
    seg = np.hypot(*(pts[1:] - pts[:-1]).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(1, int(round(s[-1] / spacing)))
    targets = np.linspace(0.0, s[-1], n + 1)
    return [(float(np.interp(t, s, pts[:, 0])), float(np.interp(t, s, pts[:, 1]))) for t in targets]


def dots_for_shape(spec, size, spacing, center):
    """Floor (x, y) dot positions for a shape drawn `size` m long, dots `spacing` apart.

    `center` = (cx, cy) in base_footprint. Uses the same drawing frame as the
    table plane in arm_geometry: u right, v away from the robot."""
    uv = ag.shape_points(spec, size, min(spacing / 4.0, 0.005))
    closed = math.hypot(uv[0][0] - uv[-1][0], uv[0][1] - uv[-1][1]) < 1e-6
    dots = resample(uv, spacing)
    if closed and len(dots) > 1:
        dots = dots[:-1]                      # last point repeats the first
    return [(float(p[0]), float(p[1])) for p in
            (ag.surface_to_base(u, v, 'table', center, 0.0) for u, v in dots)]


def order_dots(dots):
    """Nearest-neighbour order starting from the first dot (shorter, fewer big swings)."""
    left, out = list(dots), []
    out.append(left.pop(0))
    while left:
        i = min(range(len(left)), key=lambda k: math.hypot(left[k][0] - out[-1][0], left[k][1] - out[-1][1]))
        out.append(left.pop(i))
    return out


# ---------------------------------------------------------
# Joint-space interpolation for the executor
# ---------------------------------------------------------
def joint_moves(a, b, max_step_deg):
    """Servo-angle lists from a (exclusive) to b (inclusive), no joint stepping more than max_step_deg."""
    n = max(1, int(math.ceil(max(abs(u - v) for u, v in zip(a, b)) / max_step_deg)))
    return [[u + (v - u) * i / n for u, v in zip(a, b)] for i in range(1, n + 1)]


def check_servo_path(moves):
    for m in moves:
        if not servo_ok(m):
            raise PlanError('servo angle out of 0-180: %s' % ['%.1f' % v for v in m[:5]])


# ---------------------------------------------------------
# Where can a dot go?  (the arm only reaches a thin band of floor)
# ---------------------------------------------------------
def solve_el(point, pen_offset, elevation, seed=None):
    r = ag.ik(point, elevation, seed or SEED, pen_offset)
    if not r.ok:
        raise PlanError('(%.3f, %.3f, %.3f) m el %.0f deg: %s'
                        % (point[0], point[1], point[2], math.degrees(elevation), r.reason))
    return r.q


def spot_ok(x, y, floor_z, hover, pen_offset, elevation, margin=0.005):
    """True if the hover point, the floor point and floor points `margin` m either side
    in x and y are all reachable (so a small calibration error does not leave the band)."""
    try:
        for dx, dy in ((0, 0), (margin, 0), (-margin, 0), (0, margin), (0, -margin)):
            qh = solve_el((x + dx, y + dy, floor_z + hover), pen_offset, elevation)
            solve_el((x + dx, y + dy, floor_z), pen_offset, elevation, qh)
    except PlanError:
        return False
    return True


def find_spot(pen_offset, floor_z=0.0, hover=0.03, y=0.0, margin=0.005,
              elevations_deg=(-90, -85, -80, -75, -70, -65, -60, -55, -50, -45)):
    """Best floor dot position straight ahead (y fixed): the steepest marker angle
    that has a reachable spot with `margin` to spare, and the middle of that band.

    Returns (x, elevation_rad, band_min_x, band_max_x) or None."""
    for el_deg in elevations_deg:
        el = math.radians(el_deg)
        xs = [x / 1000.0 for x in range(50, 450, 2) if spot_ok(x / 1000.0, y, floor_z, hover, pen_offset, el, margin)]
        if xs:
            return (xs[len(xs) // 2], el, xs[0], xs[-1])
    return None


def min_tip_height(servo_a, servo_b, pen_offset, step_deg=1.0):
    """Lowest marker-tip z along the straight joint-space move from servo_a to servo_b."""
    return min(ag.tip(servo_to_q(m), pen_offset)[0][2] for m in joint_moves(servo_a, servo_b, step_deg))


def check_clearance(servo_a, servo_b, pen_offset, floor_z, slack=0.02, min_clear=0.008):
    """Refuse a free (joint-space) move whose tip could reach the floor, even if the marker
    is `slack` m longer than `pen_offset`. Raises PlanError with the numbers."""
    low = min_tip_height(servo_a, servo_b, pen_offset + slack) - floor_z
    start = min_tip_height(servo_a, servo_a, pen_offset + slack) - floor_z
    if low < min_clear and low > 0.002 and low >= start - 0.0005:
        # The arm is already parked this low (e.g. left at hover by the last run); a move that never takes the tip
        # lower than where it is now adds no risk, and refusing it would leave the arm stuck there.
        return low
    if low < min_clear:
        raise PlanError('this move could put the marker tip %.0f mm from the floor (need %.0f mm even '
                        'if the marker is %.0f mm longer than assumed)' % (low * 1000, min_clear * 1000, slack * 1000))
    return low


def read_valid(read_fn, tries=6, wait=0.05, sleep=None):
    """Call read_fn() until it returns 6 servo angles with no failed (-1 / out-of-range) entries.

    The driver reports -1 for a servo it could not read; that is a serial glitch, not a position.
    Raises RuntimeError if every try is bad."""
    import time
    sleep = sleep or time.sleep
    last = None
    for _ in range(tries):
        last = list(read_fn())
        if len(last) >= 6 and all(0.0 <= v <= 180.0 for v in last[:6]):
            return last
        sleep(wait)
    raise RuntimeError('servo read-back failed %d times in a row (last: %s)' % (tries, last))


# ---------------------------------------------------------
# Setup preflight: has `marker_dot.py all` (grip + probe) been run, and is the marker still held?
# ---------------------------------------------------------
SETUP_MAX_AGE_H = 24.0    # hours: a grip/probe older than this must be redone
GRIP_READ_TOL = 8.0       # deg: live gripper angle may differ this much from the angle read after gripping


def setup_checks(calib, now, grip_now, max_age_h=SETUP_MAX_AGE_H, tol=GRIP_READ_TOL):
    """The three things the setup check needs, as booleans: grip done, probe done, marker still held."""
    def fresh(key):
        t = calib.get(key)
        return t is not None and t <= now + 60.0 and now - t <= max_age_h * 3600.0
    return {'gripped': 'grip' in calib and fresh('grip_time'),
            'probed': 'pen_offset' in calib and fresh('probe_time'),
            'holding': 'grip_read' in calib and grip_now is not None and abs(grip_now - calib['grip_read']) <= tol}


def setup_problems(calib, now, grip_now, max_age_h=SETUP_MAX_AGE_H, tol=GRIP_READ_TOL):
    """Return a list of reasons the marker setup cannot be trusted (empty list = OK).

    calib: dict from ~/.marker_dot_calib.json; now: epoch seconds; grip_now: live gripper servo angle
    (None if not read). Pure function, so it is unit tested without ROS."""
    bad = []
    for key, what in (('grip', 'gripped'), ('pen_offset', 'probed')):
        if key not in calib:
            bad.append('marker not %s yet (no %s saved)' % (what, key))
    for key, what in (('grip_time', 'grip'), ('probe_time', 'probe')):
        t = calib.get(key)
        if t is None:
            bad.append('no %s time stamp (setup from an older version or never run)' % what)
        elif t > now + 60.0:
            bad.append('%s time stamp is in the future (clock changed?)' % what)
        elif now - t > max_age_h * 3600.0:
            bad.append('%s is %.1f h old (limit %.0f h)' % (what, (now - t) / 3600.0, max_age_h))
    if 'grip_read' not in calib:
        bad.append('no gripper read-back saved with the grip')
    elif grip_now is None:
        bad.append('gripper angle could not be read')
    elif abs(grip_now - calib['grip_read']) > tol:
        bad.append('gripper reads %.0f deg but was %.0f deg when it gripped (marker dropped or arm reset?)'
                   % (grip_now, calib['grip_read']))
    return bad
