"""Phase 4: setback corners (several edge fillets meeting at a vertex), D-016."""
import math
import unittest

import FreeCAD as App
import Part

from freecad.g2fillet.analysis.integrity import export_problems
from freecad.g2fillet.core.fillet import g2_fillet, required_level
from tests.corpus import KNOWN_WEAK, corner_box, corner_prism, corner_mixed_concave, corner_two_of_three, edge_near

V = App.Vector
FUSION_CENTRE = V(1.5787, 18.4213, -1.5787)  # centre vertex of Fusion's R3 setback corner (README)


def patches(result):
    """Corner patch faces (four-sided, small) among the result's fillet faces."""
    return [f for f in result.fillet_faces if len(f.Edges) == 4 and f.Area < 30]


def centre(result):
    ps = patches(result)
    return next(v.Point for v in ps[0].Vertexes
                if all(any((w.Point - v.Point).Length < 1e-9 for w in p.Vertexes) for p in ps))


class SetbackCorner(unittest.TestCase):
    def test_box_topology_like_fusion(self):
        """15 faces like Fusion's file: 3 five-sided edge fillets stopping 2R from the corner,
        6 four-sided corner patches, 6 planes."""
        shape, edges, r, _ = corner_box()
        res = g2_fillet(shape, edges, r, continuity=2)
        self.assertTrue(res.ok, res.messages)
        self.assertEqual(len(res.shape.Faces), 15)
        self.assertEqual(len(patches(res)), 6)
        five = [f for f in res.fillet_faces if len(f.Edges) == 5]
        self.assertEqual(len(five), 3)
        # each edge fillet stops at the plane 6 mm (2R) from the corner, normal to its edge
        self.assertAlmostEqual(max(f.BoundBox.XMin for f in five), 6.0, places=6)
        self.assertAlmostEqual(min(f.BoundBox.ZMax for f in five), -6.0, places=6)
        self.assertAlmostEqual(min(20.0 - f.BoundBox.YMax for f in five if f.BoundBox.XMax < 3.01), 0.0, places=6)

    def test_box_close_to_fusion(self):
        """Same layout as Fusion's corner: centre within 0.3 mm of Fusion's centre vertex."""
        shape, edges, r, _ = corner_box()
        res = g2_fillet(shape, edges, r, continuity=2)
        self.assertLess((centre(res) - FUSION_CENTRE).Length, 0.3)

    def test_custom_setback(self):
        shape, edges, r, _ = corner_box()
        res = g2_fillet(shape, edges, r, continuity=2, setback=8.0)
        self.assertTrue(res.ok, res.messages)
        five = [f for f in res.fillet_faces if len(f.Edges) == 5]
        self.assertAlmostEqual(max(f.BoundBox.XMin for f in five), 8.0, places=6)

    def test_seams(self):
        """Outer corner seams reach G<k> exactly; spokes between corner patches are G1 to well
        under the 0.05 deg tolerance (Fusion's own corner: 0.25-0.4 deg)."""
        for build in (corner_box, corner_prism, corner_mixed_concave):
            shape, edges, r, _ = build()
            for k in (2, 3):
                if (build.__name__, k) in KNOWN_WEAK:
                    continue
                res = g2_fillet(shape, edges, r, continuity=k)
                self.assertTrue(res.ok, f"{build.__name__} G{k}: {res.messages}")
                self.assertFalse(any(m.startswith("WARNING") for m in res.messages), res.messages)
                kinds = {lab.rsplit(" ", 1)[0] for lab, _ in res.reports}
                self.assertTrue({"corner/fillet seam", "corner/face seam", "corner spoke"} <= kinds, kinds)
                for lab, rep in res.reports:
                    self.assertGreaterEqual(rep.level(), required_level(lab, k), f"{build.__name__} G{k} {lab}")
                    if lab.startswith("corner spoke"):
                        self.assertLess(rep.g1, 0.02, f"{build.__name__} G{k} {lab}")
                        self.assertLess(rep.g2, 0.15, f"{build.__name__} G{k} {lab}: curvature jump")

    def test_whole_box(self):
        """All 12 edges of a box: 8 corners at once."""
        s = Part.makeBox(30, 20, 15)
        res = g2_fillet(s, list(s.Edges), 3.0, continuity=2)
        self.assertTrue(res.ok, res.messages)
        self.assertEqual(len(res.shape.Faces), 12 + 8 * 6 + 6)
        self.assertTrue(res.shape.isValid())
        self.assertEqual(export_problems(res.shape), [])
        for lab, rep in res.reports:
            self.assertGreaterEqual(rep.level(), required_level(lab, 2), lab)

    def test_refusals(self):
        shape, edges, r, _ = corner_two_of_three()
        res = g2_fillet(shape, edges, r, continuity=2)
        self.assertFalse(res.ok)
        self.assertIn("every edge at the vertex", res.messages[0])
        shape, edges, r, _ = corner_box()
        res = g2_fillet(shape, edges, 4.0, continuity=2, mode="chord")
        self.assertFalse(res.ok)
        self.assertIn("chord", res.messages[0])
        res = g2_fillet(shape, edges, r, continuity=2, setback=25.0)
        self.assertFalse(res.ok)
        self.assertTrue(res.shape.isSame(shape))


if __name__ == "__main__":
    unittest.main()
