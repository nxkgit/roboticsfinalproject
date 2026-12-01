#!/usr/bin/env python3
# Pure-Python shape generators for arm_draw.py (no ROS imports, so they can be unit tested anywhere).
# Each generator returns a list of (dy, dz) offsets in metres from the arm tip's start pose,
# beginning and ending at (0, 0).
import math

S = 0.03  # default shape size in metres (half-width). Start small!


def circle(s=S, n=36):
    return [(s * math.sin(2 * math.pi * i / n), s * (math.cos(2 * math.pi * i / n) - 1))
            for i in range(n + 1)]


def square(s=S):
    return [(0, 0), (s, 0), (s, s), (-s, s), (-s, -s), (s, -s), (s, 0), (0, 0)]


def triangle(s=S):
    return [(0, 0), (s, 0), (0, s * 1.6), (-s, 0), (0, 0)]


def star(s=S):
    pts = []
    for k in range(0, 11):  # 5-point star, points on a circle
        a = math.pi / 2 + k * 4 * math.pi / 5
        pts.append((s * math.cos(a), s * (math.sin(a) - 1)))
    return [(0, 0)] + pts[:6] + [(0, 0)]


def heart(s=S, n=40):
    pts = []
    for i in range(n + 1):
        t = 2 * math.pi * i / n
        y = 16 * math.sin(t) ** 3
        z = 13 * math.cos(t) - 5 * math.cos(2 * t) - 2 * math.cos(3 * t) - math.cos(4 * t)
        pts.append((y * s / 17.0, (z - 5) * s / 17.0))  # starts/ends at the top dip
    return [(0, 0)] + pts + [(0, 0)]


def line(s=S):
    return [(0, 0), (s * 2, 0), (0, 0)]


def zigzag(s=S):
    return [(0, 0), (s, s), (s * 2, 0), (s * 3, s), (s * 4, 0), (0, 0)]


SHAPES = {"circle": circle, "square": square, "triangle": triangle,
          "star": star, "heart": heart, "line": line, "zigzag": zigzag}


def extent(points):
    """Return (min_dy, max_dy, min_dz, max_dz) of a shape's offsets."""
    ys = [p[0] for p in points]
    zs = [p[1] for p in points]
    return min(ys), max(ys), min(zs), max(zs)
