"""Curvature combs as document geometry (works headless and in the GUI).

A comb draws, at points along a curve, a tooth along the curve's principal normal with length
proportional to curvature, plus the envelope through the tooth tips. On a G2 seam the comb is
continuous across it; on a G3 seam the envelope is also tangent-continuous.

Two kinds of source:
  * edges: comb of the edge's own curve;
  * faces: combs on cross-sections (u-isocurves) of the face, which is how a fillet's
    cross-section quality is judged.
"""
import FreeCAD as App
import Part

V = App.Vector


def curve_comb(edge, samples=60, scale=1.0, side_ref=None):
    """Teeth and envelope for an edge. Returns a list of Part edges."""
    t0, t1 = edge.ParameterRange
    teeth, tips = [], []
    for i in range(samples + 1):
        t = t0 + (t1 - t0) * i / samples
        p = edge.valueAt(t)
        k = edge.curvatureAt(t)
        if k < 1e-12:
            n = V(0, 0, 0)
        else:
            n = edge.normalAt(t)
            if side_ref is not None and n.dot(side_ref) < 0:
                n = -n
        tip = p - n * (k * scale)   # teeth on the convex side (outside of the bend)
        tips.append(tip)
        if (tip - p).Length > 1e-9:
            teeth.append(Part.LineSegment(p, tip).toShape())
    out = list(teeth)
    if len(tips) > 1:
        out.append(Part.makePolygon(tips))
    return out


def face_section_combs(face, sections=7, samples=40, scale=1.0):
    s = face.Surface
    u0, u1, v0, v1 = face.ParameterRange
    out = []
    for i in range(sections):
        u = u0 + (u1 - u0) * (i + 0.5) / sections
        c = s.uIso(u)
        e = Part.Edge(c, v0, v1)
        out += curve_comb(e, samples, scale)
    return out


def auto_scale(edges_or_faces, target_fraction=0.25):
    """Scale so the largest tooth is a fraction of the source's size."""
    kmax, size = 1e-12, 1e-9
    for sh in edges_or_faces:
        size = max(size, sh.BoundBox.DiagonalLength)
        es = sh.Edges if sh.ShapeType == "Face" else [sh]
        if sh.ShapeType == "Face":
            u0, u1, v0, v1 = sh.ParameterRange
            es = [Part.Edge(sh.Surface.uIso(0.5 * (u0 + u1)), v0, v1)]
        for e in es:
            t0, t1 = e.ParameterRange
            for i in range(21):
                kmax = max(kmax, e.curvatureAt(t0 + (t1 - t0) * i / 20))
    return target_fraction * size / kmax


class CurvatureComb:
    def __init__(self, obj, source=None):
        obj.Proxy = self
        obj.addProperty("App::PropertyLinkSubList", "Source", "Comb", "Edges or faces to comb")
        obj.addProperty("App::PropertyFloat", "Scale", "Comb", "Tooth length per unit curvature (0 = auto)")
        obj.addProperty("App::PropertyInteger", "Samples", "Comb", "Teeth per curve")
        obj.addProperty("App::PropertyInteger", "Sections", "Comb", "Cross-sections per face")
        obj.Samples = 60
        obj.Sections = 7
        if source:
            obj.Source = source

    def execute(self, obj):
        shapes = []
        for o, subs in obj.Source:
            for sname in (subs or []):
                shapes.append(o.Shape.getElement(sname))
        if not shapes:
            obj.Shape = Part.Shape()
            return
        scale = obj.Scale if obj.Scale > 0 else auto_scale(shapes)
        geo = []
        for sh in shapes:
            if sh.ShapeType == "Face":
                geo += face_section_combs(sh, obj.Sections, obj.Samples, scale)
            else:
                geo += curve_comb(sh, obj.Samples, scale)
        obj.Shape = Part.Compound(geo)


def make_comb(source, doc=None):
    """source: list of (object, [subelement names])."""
    doc = doc or App.ActiveDocument
    obj = doc.addObject("Part::FeaturePython", "CurvatureComb")
    CurvatureComb(obj, source)
    if App.GuiUp:
        obj.ViewObject.Proxy = 0
        obj.ViewObject.LineColor = (0.9, 0.3, 0.1)
        obj.ViewObject.LineWidth = 1.0
    doc.recompute()
    return obj
