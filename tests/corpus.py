"""Test corpus: every case is rebuilt from code, so it can be regenerated at any time.

Each case returns (shape, [edges], size, expectation) where expectation is "ok" or "fail".
`python tools/build_corpus.py` writes them to corpus/*.brep for viewing in FreeCAD.
"""
import math

import FreeCAD as App
import Part

V = App.Vector


def edge_near(shape, p):
    return min(shape.Edges, key=lambda e: e.distToShape(Part.Vertex(p))[0])


def _clean(shape):
    s = shape.removeSplitter()
    return s.Solids[0] if s.ShapeType != "Solid" else s


def _height_sheet(f, x0, x1, y0, y1, n=24):
    pts = [[V(x0 + (x1 - x0) * i / (n - 1), y0 + (y1 - y0) * j / (n - 1), 0) for j in range(n)] for i in range(n)]
    pts = [[V(p.x, p.y, f(p.x, p.y)) for p in row] for row in pts]
    s = Part.BSplineSurface()
    s.approximate(Points=pts, DegMin=3, DegMax=5, Tolerance=1e-6)
    return s.toShape()


def _slice_keep(solid, sheet, keep):
    from BOPTools import SplitAPI
    parts = SplitAPI.slice(solid, [sheet], "Split").Solids
    return keep(parts)


def box_convex_90():
    s = Part.makeBox(40, 20, 20)
    return s, [edge_near(s, V(20, 0, 20))], 4.0, "ok"


def box_concave_90():
    s = _clean(Part.makeBox(40, 20, 5).fuse(Part.makeBox(40, 5, 20)))
    return s, [edge_near(s, V(20, 5, 5))], 3.0, "ok"


def prism(n_sides, r=12.0, length=30.0):
    pts = [V(0, r * math.cos(2 * math.pi * i / n_sides), r * math.sin(2 * math.pi * i / n_sides)) for i in range(n_sides)]
    face = Part.Face(Part.makePolygon(pts + [pts[0]]))
    return face.extrude(V(length, 0, 0))


def wedge_120():
    s = prism(6)
    p = V(15, 12, 0)  # a long edge through vertex 0 of the hexagon
    return s, [edge_near(s, p)], 3.0, "ok"


def wedge_60():
    s = prism(3, r=14.0)
    return s, [edge_near(s, V(15, 14, 0))], 2.0, "ok"


def cylinder_plate_concave():
    s = _clean(Part.makeBox(40, 40, 5).fuse(Part.makeCylinder(8, 15, V(20, 20, 5))))
    return s, [edge_near(s, V(28, 20, 5))], 3.0, "ok"


def cylinder_top_convex():
    s = _clean(Part.makeBox(40, 40, 5).fuse(Part.makeCylinder(8, 15, V(20, 20, 5))))
    return s, [edge_near(s, V(28, 20, 20))], 3.0, "ok"


def cone_plate_concave():
    s = _clean(Part.makeBox(40, 40, 5).fuse(Part.makeCone(10, 4, 12, V(20, 20, 5))))
    return s, [edge_near(s, V(30, 20, 5))], 2.5, "ok"


def freeform_top():
    """B-spline top face meeting a planar front face at an angle that varies along the edge."""
    box = Part.makeBox(40, 20, 30)
    sheet = _height_sheet(lambda x, y: 18 + 2.0 * math.sin(x / 7.0) + 1.5 * math.cos(y / 6.0), -5, 45, -5, 25)
    s = _slice_keep(box, sheet, lambda ps: min(ps, key=lambda p: p.CenterOfMass.z))
    e = min((e for e in s.Edges if e.BoundBox.YMax < 1e-6 and e.BoundBox.ZMin > 10), key=lambda e: -e.Length)
    return s, [e], 3.0, "ok"


def freeform_both():
    """Two B-spline faces (top and front) meeting along a freeform edge."""
    s, _, _, _ = freeform_top()
    # rotating +90 deg about x maps the sheet z = f(x, y') to y = -f(x, z): keep y in [2, 4]
    front = _height_sheet(lambda x, z: -3.0 + 0.6 * math.sin(x / 6.0) + 0.4 * math.cos(z / 5.0), -5, 45, -5, 35)
    front.rotate(V(0, 0, 0), V(1, 0, 0), 90)
    s = _slice_keep(s, front, lambda ps: max(ps, key=lambda p: p.CenterOfMass.y))
    e = max((e for e in s.Edges if e.BoundBox.YMax < 5 and e.BoundBox.ZMin > 10), key=lambda e: e.Length)
    return s, [e], 2.5, "ok"


def chain_rounded_corner():
    """Phase 3: open tangent chain (line, arc, line) round a rounded vertical corner.

    The side faces are a plane, a cylinder and a plane meeting only G1, so the chain joints
    can only be G1 (OCCT's rolling-ball fillet has the same curvature jump there)."""
    s = Part.makeBox(40, 20, 20)
    s = s.makeFillet(8, [edge_near(s, V(40, 20, 10))])
    return s, [edge_near(s, V(16, 20, 20))], 3.0, "ok"


def chain_stadium_loop():
    """Phase 3: closed tangent chain (4 lines, 4 arcs) round the top of a rounded plate."""
    s = Part.makeBox(40, 20, 6)
    s = s.makeFillet(6, [edge_near(s, V(x, y, 3)) for x in (0, 40) for y in (0, 20)])
    return s, [edge_near(s, V(20, 0, 6))], 2.0, "ok"


def end_on_cylinder():
    """Phase 3: fillet ending on a curved (cylindrical, convex) end face at a slant."""
    s = _clean(Part.makeBox(40, 20, 20).common(Part.makeCylinder(30, 20, V(10, 10, 0))))
    return s, [edge_near(s, V(20, 0, 20))], 3.0, "ok"


def rib_on_cylinder():
    """Phase 3: rib top edge ending on the cylinder it stands on (end face has a seam)."""
    s = _clean(Part.makeCylinder(10, 30).fuse(Part.makeBox(30, 10, 20, V(0, -5, 0))))
    return s, [edge_near(s, V(20, 5, 20))], 3.0, "ok"


def corner_box():
    """Phase 4: setback corner, three convex 90 deg edges. The user's Fusion reference box
    (tests/reference/fusion: 30 x 20 x 40, Y-up, corner at (0, 20, 0)), R3, setback 2R."""
    s = Part.makeBox(30, 20, 40, V(0, 0, -40))
    return s, [edge_near(s, p) for p in (V(15, 20, 0), V(0, 10, 0), V(0, 20, -20))], 3.0, "ok"


def corner_prism():
    """Phase 4: asymmetric setback corner at a hexagonal prism's end (one 120 deg, two 90 deg edges)."""
    s = prism(6)
    v0 = V(0, 12, 0)
    return s, [e for e in s.Edges if any((x.Point - v0).Length < 1e-6 for x in e.Vertexes)], 2.0, "ok"


def corner_mixed_concave():
    """Phase 4: setback corner with one concave and two convex edges (end of an L-section)."""
    s = _clean(Part.makeBox(40, 20, 5).fuse(Part.makeBox(40, 5, 20)))
    return s, [edge_near(s, p) for p in (V(20, 5, 5), V(0, 12, 5), V(0, 5, 12))], 2.0, "ok"


def corner_two_of_three():
    """Phase 4: only two of the three edges at a vertex selected: refused cleanly (for now)."""
    s = Part.makeBox(30, 20, 40, V(0, 0, -40))
    return s, [edge_near(s, p) for p in (V(15, 20, 0), V(0, 10, 0))], 3.0, "fail"


def runs_out_of_room():
    """Fillet larger than the faces it must sit on: must fail cleanly."""
    s = Part.makeBox(20, 20, 3)
    return s, [edge_near(s, V(10, 0, 3))], 5.0, "fail"


# (case, level) pairs that return a valid, export-clean solid but miss a continuity target;
# each one is listed in KNOWN_ISSUES.md.
KNOWN_WEAK = {("corner_mixed_concave", 3)}

CASES = {f.__name__: f for f in [
    box_convex_90, box_concave_90, wedge_120, wedge_60, cylinder_plate_concave, cylinder_top_convex,
    cone_plate_concave, freeform_top, freeform_both, chain_rounded_corner, chain_stadium_loop,
    end_on_cylinder, rib_on_cylinder, corner_box, corner_prism, corner_mixed_concave, corner_two_of_three,
    runs_out_of_room]}
