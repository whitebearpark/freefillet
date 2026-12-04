import os
import tempfile
import unittest

import FreeCAD as App
import Part

from freecad.g2fillet.features.fillet_feature import make_g2_fillet
from freecad.g2fillet.analysis.comb import make_comb
from tests.corpus import edge_near

V = App.Vector


def edge_name(shape, edge):
    for i, e in enumerate(shape.Edges, 1):
        if e.isSame(edge):
            return f"Edge{i}"
    raise KeyError


class FeatureObject(unittest.TestCase):
    def setUp(self):
        self.doc = App.newDocument("g2f_test")
        self.box = self.doc.addObject("Part::Box", "Box")
        self.box.Length, self.box.Width, self.box.Height = 40, 20, 20
        self.doc.recompute()

    def tearDown(self):
        App.closeDocument(self.doc.Name)

    def test_create_recompute_and_change(self):
        name = edge_name(self.box.Shape, edge_near(self.box.Shape, V(20, 0, 20)))
        f = make_g2_fillet(self.box, [name], size=4.0, doc=self.doc)
        self.assertEqual(f.Status, "OK", f.Status)
        self.assertTrue(f.Shape.isValid())
        self.assertIn("G2", f.Continuity_Report)
        f.Continuity = "G3"
        self.doc.recompute()
        self.assertEqual(f.Status, "OK", f.Status)
        self.assertTrue(f.Continuity_Report.startswith("contact seam 1: G3"), f.Continuity_Report)
        # upstream change: the box gets taller, the fillet follows
        self.box.Height = 30
        self.doc.recompute()
        self.assertEqual(f.Status, "OK", f.Status)
        self.assertAlmostEqual(f.Shape.BoundBox.ZMax, 30.0, places=6)

    def test_failure_keeps_base_shape(self):
        name = edge_name(self.box.Shape, edge_near(self.box.Shape, V(20, 0, 20)))
        f = make_g2_fillet(self.box, [name], size=50.0, doc=self.doc)
        self.assertTrue(f.Status.startswith("Failed"), f.Status)
        self.assertAlmostEqual(f.Shape.Volume, self.box.Shape.Volume, places=6)

    def test_save_and_restore(self):
        name = edge_name(self.box.Shape, edge_near(self.box.Shape, V(20, 0, 20)))
        f = make_g2_fillet(self.box, [name], size=3.0, continuity="G3", doc=self.doc)
        fname = f.Name
        path = os.path.join(tempfile.mkdtemp(), "g2f.FCStd")
        self.doc.saveAs(path)
        App.closeDocument(self.doc.Name)
        self.doc = App.openDocument(path)
        f2 = self.doc.getObject(fname)
        f2.touch()
        self.doc.recompute()
        self.assertEqual(f2.Status, "OK", f2.Status)
        self.assertEqual(f2.Continuity, "G3")

    def test_comb_on_fillet_face(self):
        name = edge_name(self.box.Shape, edge_near(self.box.Shape, V(20, 0, 20)))
        f = make_g2_fillet(self.box, [name], size=4.0, doc=self.doc)
        fi = max(range(len(f.Shape.Faces)), key=lambda i: "BSpline" in f.Shape.Faces[i].Surface.TypeId)
        comb = make_comb([(f, [f"Face{fi + 1}"])], doc=self.doc)
        self.assertGreater(len(comb.Shape.Edges), 50)


if __name__ == "__main__":
    unittest.main()
