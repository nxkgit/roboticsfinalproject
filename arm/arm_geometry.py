#!/usr/bin/env python3
# ---------------------------------------------------------
# Name:   Michael Leonhard
# Course: CSIS-370 Robotics, Dr. Liu
# Final Project - Arm Drawing
#
# arm_geometry.py
# Pure Python (stdlib + numpy + the base package's shape_geometry, no ROS)
# kinematics and path planning for drawing with the X3 Plus arm.
#
# Why not MoveIt's compute_cartesian_path: the arm has 5 joints. A
# Cartesian path holds the full 6-D pose, and with KDL that fails for any
# sideways (y) move (measured in sim: 0 % reachable from every pose tried).
# Instead we solve our own IK: base yaw (joint1) + three parallel pitch
# joints (2-4) place the pen tip, and the pitch sum q2+q3+q4 fixes the
# pen's elevation. Joint 5 rolls the gripper about the pen axis, which
# does not move the tip, so it stays fixed.
#
# Frames: everything is in base_footprint (MoveIt's planning frame):
# +x forward, +y left, +z up, origin on the floor under the robot centre.
#
# Drawing surfaces (u = drawing "right", v = drawing "up", as seen by a
# person standing behind the robot):
#   table: horizontal sheet at height surface_z, pen pointing straight down.
#          (u, v) -> (cx + v, cy - u, surface_z).  Pen lifts along +z.
#   wall:  vertical sheet at x = surface_x, pen horizontal.
#          (u, v) -> (surface_x, cy - u, cz + v).  Pen lifts along -x.
#          The pen yaws with joint1 (a 5-DOF arm cannot keep it square to
#          the wall); the tilt is reported.
# ---------------------------------------------------------
import math
import os
import sys
from collections import namedtuple

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
import shape_geometry as sg  # noqa: E402  (base package; load/densify/transform shapes)

# ---------------------------------------------------------
# Kinematic chain, copied from yahboomcar_description/urdf/yahboomcar_X3plus.urdf
# (base_footprint -> arm_link5). arm_draw.py checks this against MoveIt's FK
# at start-up and refuses to run if they disagree.
# ---------------------------------------------------------
BASE_OFFSET = (0.0, 0.0, 0.076)   # base_joint (fixed): base_footprint -> base_link
#            name          xyz                         rpy                    axis          limits
CHAIN = [('arm_joint1', (0.09825, 0.0, 0.102),   (0.0, 0.0, 0.0),     (0, 0, -1), (-1.5708, 1.5708)),
         ('arm_joint2', (0.0, 0.0, 0.0405),      (-1.5708, 0.0, 0.0), (0, 0, -1), (-1.5708, 1.5708)),
         ('arm_joint3', (0.0, -0.0829, 0.0),     (0.0, 0.0, 0.0),     (0, 0, -1), (-1.5708, 1.5708)),
         ('arm_joint4', (0.0, -0.0829, 0.0),     (0.0, 0.0, 0.0),     (0, 0, -1), (-1.5708, 1.5708)),
         ('arm_joint5', (-0.00215, -0.17455, 0.0), (1.5708, 0.0, 0.0), (0, 0, 1),  (-1.5708, 3.14159))]
JOINT_NAMES = [c[0] for c in CHAIN]
LIMITS = [c[4] for c in CHAIN]
LIMIT_MARGIN = 0.02               # rad kept clear of every joint limit
PLANES = ('table', 'wall')

IKResult = namedtuple('IKResult', 'ok q err reason')
Plan = namedtuple('Plan', 'ok reason points joints times tips pen_down max_tilt')


# ---------------------------------------------------------
# Forward kinematics
# ---------------------------------------------------------
def _trans(xyz):
    T = np.eye(4)
    T[:3, 3] = xyz
    return T


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    return T


def _axis_rot(axis, q):
    """Rotation by q about a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s, C = math.cos(q), math.sin(q), 1 - math.cos(q)
    T = np.eye(4)
    T[:3, :3] = [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                 [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                 [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]
    return T


_FIXED = [_trans(xyz) @ _rpy(*rpy) for _, xyz, rpy, _, _ in CHAIN]
_BASE = _trans(BASE_OFFSET)


def fk(q):
    """4x4 pose of arm_link5 in base_footprint for 5 joint angles."""
    T = _BASE.copy()
    for Tf, (_, _, _, axis, _), qi in zip(_FIXED, CHAIN, q):
        T = T @ Tf @ _axis_rot(axis, qi)
    return T


def tip(q, pen_offset=0.0):
    """(pen tip xyz, pen axis unit vector). The pen axis is arm_link5's +z
    (it points out of the gripper); the tip is pen_offset metres along it."""
    T = fk(q)
    axis = T[:3, 2]
    return T[:3, 3] + pen_offset * axis, axis


def pen_elevation(q):
    """Pen axis angle above horizontal (rad): +pi/2 up, 0 forward, -pi/2 down."""
    return q[1] + q[2] + q[3] + math.pi / 2


# ---------------------------------------------------------
# Inverse kinematics
# ---------------------------------------------------------
def within_limits(q, margin=LIMIT_MARGIN):
    return all(lo + margin <= qi <= hi - margin for qi, (lo, hi) in zip(q, LIMITS))


# Planar geometry (q1 = 0 plane), read off CHAIN: joint2 sits above joint1;
# links 2 and 3 are L1 = L2 = 0.0829 m; joint4 -> arm_link5 is 0.17455 m along
# the link plus a 0.00215 m sideways offset. Angles below are measured from
# vertical toward +x: theta = -(cumulative pitch); negative pitch = bend forward.
SHOULDER_X = CHAIN[0][1][0]                                        # joint1 axis x
SHOULDER_Z = BASE_OFFSET[2] + CHAIN[0][1][2] + CHAIN[1][1][2]      # joint2 height
L1, L2 = -CHAIN[2][1][1], -CHAIN[3][1][1]
L3, L3_SIDE = -CHAIN[4][1][1], -CHAIN[4][1][0]


def ik(target, elevation, seed, pen_offset=0.0, q5=0.0, tol=2e-4):
    """Joint angles putting the pen tip at `target` with the pen at `elevation`.

    Closed form: q1 aims the arm plane at the target, then a two-link
    solution places joint4 so the last link (pen) has the requested
    elevation. Of the two elbow solutions inside the joint limits, the one
    nearest `seed` is returned (pass the previous solution along a path).
    The answer is re-checked with fk().
    """
    x, y, z = (float(v) for v in target)
    dx = x - SHOULDER_X
    rr = math.hypot(dx, y)
    yaw = -math.atan2(y, dx) if rr > 1e-9 else seed[0]
    th4 = math.pi / 2 - elevation
    L = L3 + pen_offset
    cands, reach = [], []
    # arm plane facing the target (r > 0) or facing away and leaning back over the base (r < 0)
    for q1, r in ((yaw, rr), (yaw - math.copysign(math.pi, yaw or 1.0), -rr)):
        # joint4 position in the arm plane (r forward, h up), relative to joint2
        wr = r - L * math.sin(th4) + L3_SIDE * math.cos(th4)
        wh = z - SHOULDER_Z - L * math.cos(th4) - L3_SIDE * math.sin(th4)
        D = math.hypot(wr, wh)
        reach.append(D)
        if D > L1 + L2 or D < abs(L1 - L2) + 1e-6:
            continue
        phi = math.atan2(wr, wh)
        alpha = math.acos(max(-1.0, min(1.0, (L1 * L1 + D * D - L2 * L2) / (2 * L1 * D))))
        beta = math.acos(max(-1.0, min(1.0, (L1 * L1 + L2 * L2 - D * D) / (2 * L1 * L2))))
        for s in (1, -1):
            th2 = phi + s * alpha
            th3 = th2 - s * (math.pi - beta)
            cands.append([q1, -th2, th2 - th3, th3 - th4, q5])
    if not cands:
        return IKResult(False, None, min(reach), 'out of reach (wrist %.1f mm from shoulder, max %.1f)'
                        % (min(reach) * 1000, (L1 + L2) * 1000))
    good = [q for q in cands if within_limits(q)]
    if not good:
        bad = sorted({JOINT_NAMES[i] for q in cands for i, (lo, hi) in enumerate(LIMITS)
                      if not lo + LIMIT_MARGIN <= q[i] <= hi - LIMIT_MARGIN})
        return IKResult(False, cands[0], 0.0, 'joint limit (%s)' % ', '.join(bad))
    q = min(good, key=lambda c: sum((a - b) ** 2 for a, b in zip(c, seed)))
    e = float(np.linalg.norm(tip(q, pen_offset)[0] - np.array([x, y, z])))
    if e > tol:
        return IKResult(False, q, e, 'IK check failed (%.2f mm)' % (e * 1000))
    return IKResult(True, q, e, '')


def default_elevation(plane):
    return -math.pi / 2 if plane == 'table' else 0.0


def nominal_seed(plane):
    """A pose on the elbow branch we want (all pitch joints bent forward)."""
    return [0.0, -0.6, -1.0, -1.54, 0.0] if plane == 'table' else [0.0, -0.8, -0.8, 0.03, 0.0]


# ---------------------------------------------------------
# Shapes on the drawing surface
# ---------------------------------------------------------
def surface_to_base(u, v, plane, center, surface):
    """Map drawing coords (u right, v up) to base_footprint xyz.

    table: center = (cx, cy), surface = sheet height z.
    wall:  center = (cy, cz), surface = wall x.
    """
    if plane == 'table':
        cx, cy = center
        return np.array([cx + v, cy - u, surface])
    cy, cz = center
    return np.array([surface, cy - u, cz + v])


def base_to_surface(p, plane, center, surface):
    """Inverse of surface_to_base: (u, v, height off the surface along the lift direction)."""
    x, y, z = p
    if plane == 'table':
        cx, cy = center
        return (cy - y, x - cx, z - surface)
    cy, cz = center
    return (cy - y, z - cz, surface - x)


def lift_vector(plane):
    return np.array([0.0, 0.0, 1.0]) if plane == 'table' else np.array([-1.0, 0.0, 0.0])


def shape_points(spec, size, step):
    """Densified (u, v) polyline of a shape scaled so its longest side is
    `size` m and its bounding box is centred on (0, 0). Lines are cut into
    pieces no longer than `step` so the IK path between points stays straight."""
    bx0, by0, bx1, by1 = sg.spec_bbox(spec)
    longest = max(bx1 - bx0, by1 - by0)
    if longest <= 0:
        raise ValueError('shape %s has zero size' % spec.get('name'))
    scale = size / longest
    off = (-scale * (bx0 + bx1) / 2, -scale * (by0 + by1) / 2)
    wps = sg.densify(sg.transform_spec(spec, scale, off), step)
    return subdivide([(w.x, w.y) for w in wps], step)


def subdivide(pts, step):
    out = [tuple(pts[0])]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)))
        out += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(1, n + 1)]
    return out


def segment3(a, b, step):
    """Points from a (exclusive) to b (inclusive), at most `step` apart."""
    n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
    return [a + (b - a) * i / n for i in range(1, n + 1)]


def plan_drawing(spec, plane='table', size=0.06, center=None, surface=None, lift=0.02,
                 pen_offset=0.0, elevation=None, step=0.002, speed=0.02, joint_speed=0.3,
                 settle=0.5, seed=None):
    """Plan pen-tip points, joint angles and timestamps for one shape.

    Path: hover `lift` m off the start point -> pen down -> trace the shape
    -> pen up. Every point is solved with IK from the previous solution; the
    plan is refused (ok=False, reason) if any point is unreachable, hits a
    joint limit, or the joints would jump between neighbouring points.
    Timing: each step takes max(dist / speed, max |dq| / joint_speed).
    """
    if plane not in PLANES:
        raise ValueError('plane must be one of %s' % (PLANES,))
    center = center if center is not None else DEFAULTS[plane]['center']
    surface = surface if surface is not None else DEFAULTS[plane]['surface']
    elevation = default_elevation(plane) if elevation is None else elevation
    seed = list(seed) if seed is not None else nominal_seed(plane)

    uv = shape_points(spec, size, step)
    drawn = [surface_to_base(u, v, plane, center, surface) for u, v in uv]
    up = lift_vector(plane) * lift
    hover0, hover1 = drawn[0] + up, drawn[-1] + up
    pts = [hover0] + segment3(hover0, drawn[0], step)
    pen = [False] * len(pts)
    pts += drawn[1:]
    pen += [True] * (len(drawn) - 1)
    lift_pts = segment3(drawn[-1], hover1, step)
    pts += lift_pts
    pen += [False] * len(lift_pts)
    pen[len(segment3(hover0, drawn[0], step))] = True     # the touch-down point itself

    joints, q = [], seed
    for i, p in enumerate(pts):
        r = ik(p, elevation, q, pen_offset, q5=seed[4])
        if not r.ok:
            return Plan(False, 'point %d/%d at (%.3f, %.3f, %.3f) m: %s'
                        % (i + 1, len(pts), p[0], p[1], p[2], r.reason), pts, joints, [], [], pen, 0.0)
        if joints:
            jump = max(abs(a - b) for a, b in zip(r.q, joints[-1]))
            if jump > 0.2:
                return Plan(False, 'point %d: joints jump %.2f rad (elbow flip?)' % (i + 1, jump),
                            pts, joints, [], [], pen, 0.0)
        joints.append(r.q)
        q = r.q

    times, t = [0.0], 0.0
    for i in range(1, len(pts)):
        d = float(np.linalg.norm(pts[i] - pts[i - 1]))
        dq = max(abs(a - b) for a, b in zip(joints[i], joints[i - 1]))
        t += max(d / speed, dq / joint_speed, 1e-3)
        if pen[i] and not pen[i - 1]:
            t += settle                     # let the pen settle on the paper before moving
        times.append(t)

    tips, tilt = [], 0.0
    for qq in joints:
        p, a = tip(qq, pen_offset)
        tips.append(p)
        if plane == 'wall':                 # angle between pen axis and the wall normal (+x)
            tilt = max(tilt, math.acos(max(-1.0, min(1.0, a[0]))))
    return Plan(True, '', pts, joints, times, tips, pen, tilt)


def velocities(joints, times):
    """Central-difference joint velocities, zero at both ends."""
    n = len(joints)
    out = [[0.0] * 5 for _ in range(n)]
    for i in range(1, n - 1):
        dt = times[i + 1] - times[i - 1]
        out[i] = [(b - a) / dt for a, b in zip(joints[i - 1], joints[i + 1])]
    return out


def scan_workspace(plane, surface, pen_offset=0.0, elevation=None, res=0.005):
    """Reachable grid on a drawing surface and the largest axis-aligned square in it.

    Returns (side, center, n_reachable): side in m, center in the same form
    plan_drawing() takes ((x, y) for table, (y, z) for wall). IK + joint
    limits only; arm_draw.py also checks collisions with MoveIt.
    """
    elevation = default_elevation(plane) if elevation is None else elevation
    seed = nominal_seed(plane)
    if plane == 'table':
        A, B = np.arange(0.05, 0.45, res), np.arange(-0.25, 0.25 + 1e-9, res)     # x, y
        pt = lambda a, b: (a, b, surface)                                           # noqa: E731
    else:
        A, B = np.arange(-0.25, 0.25 + 1e-9, res), np.arange(0.0, 0.55, res)       # y, z
        pt = lambda a, b: (surface, a, b)                                           # noqa: E731
    run = np.zeros((len(A), len(B)), int)        # largest-square dynamic programme
    best, n = (0, None), 0
    for i, a in enumerate(A):
        for j, b in enumerate(B):
            if ik(pt(a, b), elevation, seed, pen_offset).ok:
                n += 1
                run[i, j] = 1 if i == 0 or j == 0 else 1 + min(run[i - 1, j], run[i, j - 1], run[i - 1, j - 1])
                if run[i, j] > best[0]:
                    k = run[i, j] - 1
                    best = (run[i, j], (float(a - k * res / 2), float(b - k * res / 2)))
    return max(0.0, (best[0] - 1) * res), best[1], n


# Defaults from scan_workspace with pen_offset = 0 (pen tip at the arm_link5
# origin, roughly the fingertips), checked collision-free in the MoveIt sim:
#   wall  x = 0.42 m, pen horizontal: ~0.10 m square centred at y 0.0, z 0.23
#   table z = 0.04 m, pen down:       ~0.04 m square centred at x 0.24, y -0.02
# Re-run `arm_draw.py --scan` after measuring how far your pen sticks out.
DEFAULTS = {'table': {'center': (0.24, -0.02), 'surface': 0.04, 'size': 0.03},
            'wall': {'center': (0.0, 0.23), 'surface': 0.42, 'size': 0.06}}
