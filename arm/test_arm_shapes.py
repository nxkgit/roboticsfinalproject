#!/usr/bin/env python3
import math
import unittest

import arm_shapes as sh


class ArmShapesTest(unittest.TestCase):
    def test_every_shape_starts_and_ends_at_origin(self):
        for name, fn in sh.SHAPES.items():
            pts = fn()
            self.assertAlmostEqual(pts[0][0], 0, places=9, msg=name)
            self.assertAlmostEqual(pts[0][1], 0, places=9, msg=name)
            self.assertAlmostEqual(pts[-1][0], 0, places=9, msg=name)
            self.assertAlmostEqual(pts[-1][1], 0, places=9, msg=name)

    def test_size_scales_extent(self):
        for name, fn in sh.SHAPES.items():
            a = sh.extent(fn(0.01))
            b = sh.extent(fn(0.02))
            for x, y in zip(a, b):
                self.assertAlmostEqual(y, 2 * x, places=9, msg=name)

    def test_shapes_stay_within_reasonable_reach(self):
        # No shape may wander more than 5 sizes from the start pose.
        for name, fn in sh.SHAPES.items():
            lo_y, hi_y, lo_z, hi_z = sh.extent(fn(0.03))
            for v in (lo_y, hi_y, lo_z, hi_z):
                self.assertLessEqual(abs(v), 5 * 0.03, msg=name)

    def test_circle_radius(self):
        s = 0.05
        for dy, dz in sh.circle(s):
            self.assertAlmostEqual(math.hypot(dy, dz + s), s, places=9)


if __name__ == "__main__":
    unittest.main()
