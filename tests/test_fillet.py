import math
import unittest

import FreeCAD as App
import Part

from freecad.g2fillet.analysis.integrity import export_problems
from freecad.g2fillet.core.fillet import g2_fillet, chord_to_radius, required_level
from tests.corpus import CASES, KNOWN_WEAK, box_convex_90, wedge_120, freeform_top, freeform_both

V = App.Vector


class CorpusAllLevels(unittest.TestCase):
    """Every corpus case at G1/G2/G3: valid solid and the requested level on every seam."""

    def run_case(self, name, k):
        shape, edges, size, expect = CASES[name]()
        r = g2_fillet(shape, edges, size, continuity=k)
        if expect == "fail":
            self.assertFalse(r.ok, f"{name}: expected a clean failure")
            self.assertTrue(r.shape.isSame(shape), "original shape must be returned on failure")
            self.assertTrue(r.messages)
            return
        self.assertTrue(r.ok, f"{name} G{k}: {r.messages}")
        self.assertTrue(r.shape.isValid())
        self.assertEqual(len(r.shape.Solids), 1)
        self.assertGreater(r.shape.Volume, 0)
        # removing a fillet's worth of material: a little, never more than the scaffold strip
        self.assertLess(r.shape.Volume, shape.Volume + 1e-6 if "concave" not in name else shape.Volume * 1.1)
        self.assertGreaterEqual(len(r.reports), 2, "both contact seams must be measured")
        # export-clean: small tolerances, 2D curves agree with 3D (other CAD trims with them)
        self.assertEqual(export_problems(r.shape), [], f"{name} G{k}")
        r.shape.check(True)  # strict BOP check: raises on e.g. a curve-on-surface off its tolerance
        if (name, k) in KNOWN_WEAK:
            return
        for label, rep in r.reports:
            self.assertGreaterEqual(rep.level(), required_level(label, k), f"{name} G{k} {label}: {rep.summary()}")


def _make(name, k):
    return lambda self: self.run_case(name, k)


for _name in CASES:
    for _k in (1, 2, 3):
        setattr(CorpusAllLevels, f"test_{_name}_G{_k}", _make(_name, _k))


class ChordMode(unittest.TestCase):
    def contact_chord(self, result, shape):
        """Distance between the two contact lines, measured at the middle of the fillet."""
        ff = result.fillet_faces[0]
        a, b = sorted(ff.Edges, key=lambda e: -e.Length)[:2]
        p = a.valueAt(0.5 * sum(a.ParameterRange))
        return b.distToShape(Part.Vertex(p))[0]

    def test_chord_box_edge(self):
        shape, edges, _, _ = box_convex_90()
        r = g2_fillet(shape, edges, 5.0, continuity=2, mode="chord")
        self.assertTrue(r.ok, r.messages)
        self.assertAlmostEqual(self.contact_chord(r, shape), 5.0, places=5)

    def test_chord_120_degree_edge(self):
        shape, edges, _, _ = wedge_120()
        r = g2_fillet(shape, edges, 4.0, continuity=3, mode="chord")
        self.assertTrue(r.ok, r.messages)
        self.assertAlmostEqual(self.contact_chord(r, shape), 4.0, places=5)

    def test_chord_radius_formula(self):
        shape, edges, _, _ = box_convex_90()
        self.assertAlmostEqual(chord_to_radius(shape, edges[0], math.sqrt(2) * 3.0), 3.0, places=9)

    def test_chord_freeform_constant_angle(self):
        # the top face is flat across y at y = 0, so this freeform edge keeps a 90 deg angle
        shape, edges, _, _ = freeform_top()
        r = g2_fillet(shape, edges, 4.0, continuity=2, mode="chord")
        self.assertTrue(r.ok, r.messages)
        self.assertAlmostEqual(self.contact_chord(r, shape), 4.0, delta=4.0 * 2e-3)

    def test_chord_varying_angle_refused_cleanly(self):
        shape, edges, _, _ = freeform_both()
        r = g2_fillet(shape, edges, 3.0, continuity=2, mode="chord")
        self.assertFalse(r.ok)
        self.assertIn("contact", r.messages[0])


class SectionShape(unittest.TestCase):
    """Cross-sections must be fair: no curvature sign change (no wiggle) across the fillet."""

    def test_no_inflection_any_tension(self):
        shape, edges, size, _ = box_convex_90()
        for k in (1, 2, 3):
            for tension in (0.0, 0.25, 0.5, 0.75, 1.0):
                r = g2_fillet(shape, edges, size, continuity=k, tension=tension)
                self.assertTrue(r.ok, f"G{k} tension {tension}: {r.messages}")
                face = r.fillet_faces[0]
                s = face.Surface
                u0, u1, v0, v1 = s.bounds()
                c = Part.Edge(s.uIso(0.5 * (u0 + u1)))
                # signed curvature in the section plane: sign of (d1 x d2) . plane normal
                ref = None
                for i in range(1, 40):
                    t = v0 + (v1 - v0) * i / 40
                    d1 = c.derivative1At(t)
                    d2 = c.derivative2At(t)
                    z = d1.cross(d2)
                    if z.Length < 1e-12:
                        continue
                    if ref is None:
                        ref = z
                    self.assertGreaterEqual(z.dot(ref), -1e-9, f"G{k} tension {tension}: inflection at t={t:.3f}")

    def test_fair_sections_no_inflection_any_angle(self):
        """Section poles alone: turns 20-160 deg, G2/G3, tension 0..1, planar faces."""
        from freecad.g2fillet.core.blend import EndData, section_poles
        V = App.Vector
        for turn in (20, 45, 63, 90, 120, 160):
            th = math.radians(turn)
            d = math.tan(th / 2)
            ua, ub = V(-1, 0, 0), V(-math.cos(math.pi - th), math.sin(math.pi - th), 0)
            pa, pb = ua * d, ub * d
            ta, tb = ua * -1, ub * -1
            na = V(0, 0, 1).cross(ta) if V(0, 0, 1).cross(ta).dot(pb - pa) > 0 else V(0, 0, 1).cross(ta) * -1
            nb = V(0, 0, 1).cross(tb) if V(0, 0, 1).cross(tb).dot(pa - pb) > 0 else V(0, 0, 1).cross(tb) * -1
            a = EndData(pa, ta, na, V(0, 0, 1), 0.0, 0.0)
            b = EndData(pb, tb, nb, V(0, 0, 1), 0.0, 0.0)
            for k in (2, 3):
                for tension in (0.0, 0.5, 1.0):
                    c = Part.BezierCurve()
                    c.setPoles(section_poles(a, b, k, tension))
                    zs = [c.getD2(i / 200)[1].cross(c.getD2(i / 200)[2]).z for i in range(2, 199)]
                    big = max(abs(z) for z in zs)
                    self.assertTrue(min(zs) > -1e-9 * big or max(zs) < 1e-9 * big,
                                    f"turn {turn} G{k} tension {tension}: inflection")


if __name__ == "__main__":
    unittest.main()
