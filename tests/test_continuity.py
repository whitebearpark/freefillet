import math
import unittest

import FreeCAD as App
import Part

from freecad.g2fillet.analysis.continuity import seam_report
from freecad.g2fillet.core.section import normal_curvature, section_curvature, unit
from tests.helpers import graph_face, seam_edge

V = App.Vector


def level(a_coeffs, b_coeffs):
    fa = graph_face(a_coeffs, -1.0, 0.0)
    fb = graph_face(b_coeffs, 0.0, 1.0)
    rep = seam_report(fa, fb, seam_edge(fa), samples=12, ref_radius=1.0)
    return rep


class KnownJoins(unittest.TestCase):
    """Joins whose continuity is known exactly, built from polynomial graphs."""

    def check(self, a, b, expected):
        rep = level(a, b)
        self.assertEqual(rep.level(), expected, rep.summary())

    def test_flat_g0_kink(self):
        self.check([0], [0, 0.3], 0)

    def test_flat_g1(self):
        self.check([0], [0, 0, 0.5], 1)

    def test_flat_g2(self):
        self.check([0], [0, 0, 0, 0.5], 2)

    def test_flat_g3(self):
        self.check([0], [0, 0, 0, 0, 0.5], 3)

    def test_curved_g1(self):
        self.check([0, 0, 0.4, 0.2], [0, 0, 0.6, 0.2], 1)

    def test_curved_g2(self):
        self.check([0, 0, 0.4, 0.2], [0, 0, 0.4, 0.5], 2)

    def test_curved_g3(self):
        self.check([0, 0, 0.4, 0.2], [0, 0, 0.4, 0.2, 0.3], 3)

    def test_sloped_g3(self):
        # non-zero slope at the seam: curvature formula must include the slope terms
        self.check([0, 0.5, 0.4, 0.2], [0, 0.5, 0.4, 0.2, 0.3], 3)

    def test_sloped_g2_not_g3(self):
        self.check([0, 0.5, 0.4, 0.2], [0, 0.5, 0.4, 0.6], 2)

    def test_gap_detected(self):
        fa = graph_face([0], -1.0, 0.0)
        fb = graph_face([0.01], 0.0, 1.0)
        rep = seam_report(fa, fb, seam_edge(fa), samples=5, ref_radius=1.0)
        self.assertEqual(rep.level(), -1, rep.summary())


class SectionMath(unittest.TestCase):
    def test_cylinder_curvature_numeric_matches_analytic(self):
        R = 3.0
        cyl = Part.makeCylinder(R, 10).Faces[0]
        s = cyl.Surface
        u, v = 0.3, 2.0
        P = s.value(u, v)
        T = V(0, 0, 1)
        N = unit(cyl.normalAt(u, v))
        W = unit(T.cross(N))
        num = section_curvature(s, P, T, W, N, (u, v), +1, 0.1)
        ana = normal_curvature(s, u, v, W, N)
        self.assertAlmostEqual(num["k"], -1.0 / R, places=6)
        self.assertAlmostEqual(ana, -1.0 / R, places=9)
        self.assertAlmostEqual(num["dk"], 0.0, places=4)


if __name__ == "__main__":
    unittest.main()
