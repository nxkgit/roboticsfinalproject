#!/usr/bin/env python3
# ---------------------------------------------------------
# Name:   Michael Leonhard
# Course: CSIS-370 Robotics, Dr. Liu
# Final Project - Dot drawing
#
# dot_plan.py
# Pure Python (stdlib + shape_geometry, no ROS): plan "stop, drop a dot, move on"
# drawing of a shape from shapes/*.yaml.
#
# The arm drops its marker at one fixed spot ahead of the base (`dot_ahead`
# metres along the robot's heading), so the base has to carry that spot along the
# shape. For every dot we compute the robot pose that puts the spot on the dot:
#     robot = dot - dot_ahead * (cos heading, sin heading)
# `heading` is the direction of travel along the shape at that dot. A corner dot
# belongs to the side that arrives at it; the next side's first dot has the new
# heading, so the robot turns in place (90 degrees for a square) before moving on.
#
# Frame: "plan frame" = the robot's start pose (origin, +x forward). The first
# robot pose is the start pose itself (turned to the first heading if needed).
# ---------------------------------------------------------
import math
import os
import sys
from collections import namedtuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import shape_geometry as sg  # noqa: E402

Dot = namedtuple('Dot', 'x y heading side')             # world position of the dot
Pose = namedtuple('Pose', 'x y yaw')
DotPlan = namedtuple('DotPlan', 'dots poses dot_ahead size spacing closed')

MIN_SIDE = 0.05


def leg_points(wps):
    """Split densified waypoints into legs that end at stop points (segment ends)."""
    legs, cur = [], [(wps[0].x, wps[0].y)]
    for w in wps[1:]:
        cur.append((w.x, w.y))
        if w.stop:
            legs.append(cur)
            cur = [(w.x, w.y)]
    if len(cur) > 1:
        legs.append(cur)
    return legs


def _along(poly, s):
    """(x, y, heading) at arc length s along a polyline; heading of the piece containing s."""
    acc = 0.0
    for (x0, y0), (x1, y1) in zip(poly, poly[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg <= 1e-12:
            continue
        if s <= acc + seg + 1e-9:
            t = max(0.0, min(1.0, (s - acc) / seg))
            return x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, math.atan2(y1 - y0, x1 - x0)
        acc += seg
    (x0, y0), (x1, y1) = poly[-2], poly[-1]
    return x1, y1, math.atan2(y1 - y0, x1 - x0)


def _length(poly):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poly, poly[1:]))


def rotate_spec(spec, angle):
    """Rotate a spec about the origin (counter-clockwise, radians). Used so a shape's "up" can point away from the
    robot's start (+x), which is what a person standing behind the robot sees as up on the floor."""
    c, s = math.cos(angle), math.sin(angle)

    def rot(p):
        return [c * p[0] - s * p[1], s * p[0] + c * p[1]]
    out = dict(spec)
    out['start'] = rot(spec['start'])
    out['segments'] = []
    for seg in spec['segments']:
        seg = dict(seg)
        for key in ('to', 'center'):
            if key in seg:
                seg[key] = rot(seg[key])
        out['segments'].append(seg)
    return out


def split_strokes(spec):
    """Split a spec into strokes at its `move` and `dot` segments.

    Returns [('line', sub_spec) | ('dot', (x, y))]: each sub_spec is a normal continuous spec (its own start and
    line/arc segments). A `move` ends the stroke before it and starts the next one at its target. A `dot` is a stroke
    of its own at the current point; drawing continues from there if more line/arc segments follow."""
    strokes, start, segs = [], tuple(spec['start']), []

    def end_of(st, sg_list):
        w = sg.densify({'start': list(st), 'segments': sg_list}, 1.0)[-1]
        return (w.x, w.y)

    def flush():
        if segs:
            strokes.append(('line', {'name': spec.get('name'), 'start': list(start), 'segments': list(segs)}))
    for seg in spec['segments']:
        if seg['type'] == 'move':
            flush()
            start, segs = (float(seg['to'][0]), float(seg['to'][1])), []
        elif seg['type'] == 'dot':
            here = end_of(start, segs)
            flush()
            strokes.append(('dot', here))
            start, segs = here, []
        else:
            segs.append(seg)
    flush()
    return strokes


def plan_dots(spec, size, spacing, dot_ahead, max_chord=0.01):
    """Plan dots along `spec` scaled so its longest side is `size` m, one every <= `spacing` m.

    Returns a DotPlan: dots (world position + heading), poses (the robot pose for each dot),
    both in the plan frame. Raises ValueError for sizes/spacings that make no sense."""
    if size < MIN_SIDE:
        raise ValueError('size %.3f m is below the %.2f m minimum' % (size, MIN_SIDE))
    if spacing <= 0 or spacing > size:
        raise ValueError('spacing must be > 0 and no larger than the size')
    if dot_ahead <= 0:
        raise ValueError('dot_ahead must be positive')
    bx0, by0, bx1, by1 = sg.spec_bbox(spec)
    longest = max(bx1 - bx0, by1 - by0)
    if longest <= 0:
        raise ValueError('shape %s has zero size' % spec.get('name'))
    scale = size / longest
    sx, sy = spec['start']
    scaled = sg.transform_spec(spec, scale, (-scale * sx, -scale * sy))      # start vertex at (0, 0)
    if spec.get('rotate_deg'):
        scaled = rotate_spec(scaled, math.radians(spec['rotate_deg']))
    raw = []                      # (x, y, heading, side) relative to the shape start
    side = 0
    closed = False
    strokes = split_strokes(scaled)
    for si, (kind, sub) in enumerate(strokes):
        if kind == 'dot':
            raw.append((sub[0], sub[1], None, side))     # heading filled in below
            side += 1
            continue
        stroke = []
        for k, poly in enumerate(leg_points(sg.densify(sub, max_chord))):
            n = max(1, int(math.ceil(_length(poly) / spacing - 1e-9)))
            step = _length(poly) / n
            for i in range(0 if k == 0 else 1, n + 1):
                x, y, h = _along(poly, step * i)
                stroke.append((x, y, h, side + k))
        side = stroke[-1][3] + 1
        if len(stroke) > 1 and math.hypot(stroke[0][0] - stroke[-1][0], stroke[0][1] - stroke[-1][1]) < 1e-6:
            stroke.pop()          # the last dot would sit on the first one
            closed = len(strokes) == 1
        raw.extend(stroke)
    last = next((r[2] for r in raw if r[2] is not None), 0.0)
    for i, r in enumerate(raw):   # a single-dot stroke keeps the heading of the dot before it: no turn needed
        if r[2] is None:
            raw[i] = (r[0], r[1], last, r[3])
        last = raw[i][2]

    h0 = raw[0][2]
    ox, oy = dot_ahead * math.cos(h0), dot_ahead * math.sin(h0)             # first robot pose = the start pose
    dots = [Dot(x + ox, y + oy, h, side) for x, y, h, side in raw]
    poses = [Pose(d.x - dot_ahead * math.cos(d.heading), d.y - dot_ahead * math.sin(d.heading), d.heading)
             for d in dots]
    return DotPlan(dots, poses, dot_ahead, size, spacing, closed)


def footprint_box(poses, robot_r):
    """(xmin, ymin, xmax, ymax) the robot body needs: all poses grown by its radius."""
    xs, ys = [p.x for p in poses], [p.y for p in poses]
    return (min(xs) - robot_r, min(ys) - robot_r, max(xs) + robot_r, max(ys) + robot_r)


def dot_box(dots, margin=0.0):
    xs, ys = [d.x for d in dots], [d.y for d in dots]
    return (min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin)


def path_moves(poses, start=Pose(0.0, 0.0, 0.0)):
    """Moves between consecutive poses: (turn_rad, distance_m). Turns happen before translating."""
    out, prev = [], start
    for p in poses:
        out.append((sg.wrap_angle(p.yaw - prev.yaw), math.hypot(p.x - prev.x, p.y - prev.y)))
        prev = p
    return out


def dot_seconds(hover, press_mm, descent_speed, dwell, overhead=1.0):
    """Time for the arm to drop one dot: down, rest, up, plus about a second of waits and read-backs."""
    return 2.0 * (hover + press_mm / 1000.0) / descent_speed + dwell + overhead


def estimate_seconds(poses, speed, turn_rate, dot_seconds, start=Pose(0.0, 0.0, 0.0), settle=1.0):
    t = 0.0
    for turn, dist in path_moves(poses, start):
        t += abs(turn) / turn_rate + dist / speed + settle + dot_seconds
    return t


def to_odom(pose, odom0):
    """Plan-frame pose -> odom frame, given the robot's odom pose (x0, y0, yaw0) at the start."""
    x0, y0, yaw0 = odom0
    c, s = math.cos(yaw0), math.sin(yaw0)
    return Pose(x0 + c * pose.x - s * pose.y, y0 + s * pose.x + c * pose.y, sg.wrap_angle(yaw0 + pose.yaw))


def dot_world(pose, dot_ahead):
    """Where the arm's dot spot lands for a robot pose (any frame)."""
    return (pose.x + dot_ahead * math.cos(pose.yaw), pose.y + dot_ahead * math.sin(pose.yaw))
