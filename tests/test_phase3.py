"""Phase 3: tangent edge chains and fillets ending on curved end faces."""
import unittest

import FreeCAD as App
import Part

from freecad.g2fillet.core.fillet import g2_fillet, tangent_chain, JOINT
from tests.corpus import (chain_rounded_corner, chain_stadium_loop, end_on_cylinder, rib_on_cylinder,
                          box_convex_90, edge_near)

V = App.Vector


def joints(result):
    return [(lab, rep) for lab, rep in result.reports if lab.startswith(JOINT)]


class TangentChains(unittest.TestCase):
    def test_chain_detection(self):
        shape, edges, _, _ = chain_rounded_corner()
        self.assertEqual(len(tangent_chain(shape, edges[0])), 3)
        shape, edges, _, _ = chain_stadium_loop()
        self.assertEqual(len(tangent_chain(shape, edges[0])), 8)
        shape, edges, _, _ = box_convex_90()
        self.assertEqual(len(tangent_chain(shape, edges[0])), 1)

    def test_joints(self):
        """Neighbouring blends share their joint section and are G1 across it (angle ~ 0).

        At a flat-to-round joint the faces themselves are only G1, so the rolling-ball fillet's
        curvature jumps there; ours must not jump more (a bigger jump would mean the joint
        construction bends the blend). Straight segments stay exactly straight up to the joint.
        """
        for build, n_faces, n_joints in ((chain_rounded_corner, 3, 2), (chain_stadium_loop, 8, 8)):
            shape, edges, size, _ = build()
            ref = max(rep.g2 for _, rep in joints(g2_fillet(shape, edges, size, continuity=1)))
            for k in (2, 3):
                r = g2_fillet(shape, edges, size, continuity=k)
                self.assertTrue(r.ok, r.messages)
                self.assertEqual(len(r.fillet_faces), n_faces)
                js = joints(r)
                self.assertEqual(len(js), n_joints)
                for lab, rep in js:
                    self.assertLess(rep.g0, 1e-9, f"{build.__name__} G{k} {lab}")
                    self.assertLess(rep.g1, 1e-3, f"{build.__name__} G{k} {lab}: {rep.summary()}")
                    self.assertLess(rep.g2, ref * 1.05, f"{build.__name__} G{k} {lab}: vs rolling ball {ref:.3f}")
                for f in r.fillet_faces:
                    if not all(e.Curve.TypeId == "Part::GeomLine" for e in f.Edges if e.Length > 5):
                        continue
                    u0, u1, v0, v1 = f.Surface.bounds()
                    for j in range(11):
                        c = f.Surface.vIso(v0 + (v1 - v0) * j / 10)
                        bend = max(c.curvature(u0 + (u1 - u0) * i / 200) for i in range(201))
                        self.assertLess(bend, 1e-6, f"{build.__name__} G{k}: straight segment bends")

    def test_two_edges_of_one_chain(self):
        """Selecting several edges of the same chain fillets the chain once."""
        shape, edges, size, _ = chain_stadium_loop()
        other = edge_near(shape, V(20, 20, 6))
        r = g2_fillet(shape, [edges[0], other], size, continuity=2)
        self.assertTrue(r.ok, r.messages)
        self.assertEqual(len(r.fillet_faces), 8)

    def test_chord_mode_on_chain(self):
        shape, edges, _, _ = chain_rounded_corner()
        r = g2_fillet(shape, edges, 4.0, continuity=2, mode="chord")
        self.assertTrue(r.ok, r.messages)


class CurvedEndFaces(unittest.TestCase):
    def cap_on_end_face(self, build):
        shape, edges, size, _ = build()
        for k in (2, 3):
            r = g2_fillet(shape, edges, size, continuity=k)
            self.assertTrue(r.ok, r.messages)
            ff = r.fillet_faces[0]
            curved = [f for f in r.shape.Faces if "Cylinder" in f.Surface.TypeId]
            caps = [(e, f) for f in curved for e in f.Edges if any(e.isSame(x) for x in ff.Edges)]
            self.assertEqual(len(caps), 1, "one end edge shared with the curved end face")
            e, f = caps[0]
            a, b = e.ParameterRange
            for i in range(21):
                p = e.valueAt(a + (b - a) * i / 20)
                u, v = f.Surface.parameter(p)
                self.assertLess((f.Surface.value(u, v) - p).Length, 1e-5)
                u, v = ff.Surface.parameter(p)
                self.assertLess((ff.Surface.value(u, v) - p).Length, 1e-5)

    def test_end_on_cylinder(self):
        self.cap_on_end_face(end_on_cylinder)

    def test_rib_on_cylinder(self):
        self.cap_on_end_face(rib_on_cylinder)


if __name__ == "__main__":
    unittest.main()
