# Phase 0 spike report

FreeCAD 1.1.3, OCCT 7.9.3, Python 3.14.10

| API | Result | Notes |
| --- | --- | --- |
| Part.OffsetSurface | works | offset value ok: Vector (2.0, -0.5, 0.5) |
| Surface-surface intersection (Plane.intersect) | works | 1 curve(s), type Line |
| BSpline surface derivatives getD0..getDN / curvature | works | getDN orders up to 3 ok (Vector (0.0, 0.0, 0.0)), kmax=0.3662 |
| Part.makeFilletShape / Shape.makeFillet (OCCT G1 fillet) | works | valid=True, faces=7 |
| Variable-radius fillet (makeFillet(r1, r2, edges)) | works | valid=True, faces=7 |
| Shape.replaceShape (swap a face, keep edges) | works | valid solid=True, volume 991.415927 vs 991.415927; needs face orientation matched and pcurves added (see DECISIONS D-004) |
| Part.Face(surface, wire) keeps edges but adds no pcurves | works | valid before ShapeFix.Edge=False, after=True (edges kept in place) |
| Part.GeomPlate (Part.makeFilledFace / GeomPlate) | works | Part names: ['GeomPlate', 'PlateSurface', 'makeFilledFace', 'makeFilledSurface']; makeFilledFace valid=True |
| Part.Filling via App document (BRepFill_Filling with G1/G2 orders) | works | Surface::Filling recompute ok, valid=True; orders are 0..2 (G0..G2) |
| Face splitting (generalFuse / Part.BOPTools.SplitAPI) | works | slice -> 2 faces; generalFuse ok (2 faces) |
| Sewing (Shape.sewShape / Part.Shell + Part.Solid) | works | solid valid=True, volume=1000.000 |
| Edge pcurve access (Face.curveOnSurface / Edge.curveOnSurface) | works | curveOnSurface -> Line2d, range 0.00..10.00 |
| Face.isPartOfDomain / Surface.parameter | works | parameter=(5.00,-5.00) inDomain=True |
| BSplineSurface.buildFromPolesMultsKnots degree 7 / approximate | works | deg7 ok (7,7); approximate ok (5,5) |
| Curves workbench (optional) | works | not installed here; not required (built-in zebra and combs) |
