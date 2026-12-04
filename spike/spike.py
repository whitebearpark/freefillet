"""Phase 0 spike: check that the FreeCAD/OCCT Python APIs the plan depends on work.

Run headless:  FreeCADCmd spike/spike.py   (or: freecadcmd -c "exec(open('spike/spike.py').read())")
Writes spike/SPIKE_REPORT.md.
"""
import os
import sys
import traceback

import FreeCAD as App
import Part

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.path.join(os.getcwd(), "spike")
V = App.Vector
results = []


def check(name):
    def deco(fn):
        try:
            note = fn()
            results.append((name, "works", note or ""))
        except Exception as exc:  # noqa: BLE001 - spike records every failure
            results.append((name, "FAILS", f"{type(exc).__name__}: {exc}"))
            traceback.print_exc()
        return fn
    return deco


box = Part.makeBox(10, 10, 10)


def top_front_edge(shape):
    for e in shape.Edges:
        a, b = e.Vertexes[0].Point, e.Vertexes[1].Point
        if abs(a.y) < 1e-9 and abs(b.y) < 1e-9 and abs(a.z - 10) < 1e-9 and abs(b.z - 10) < 1e-9:
            return e
    raise RuntimeError("edge not found")


@check("Part.OffsetSurface")
def _():
    f = box.Faces[0]
    off = Part.OffsetSurface(f.Surface, 2.0)
    p = off.value(0.5, 0.5)
    return f"offset value ok: {p}"


@check("Surface-surface intersection (Plane.intersect)")
def _():
    s1 = Part.Plane(V(0, 0, 8), V(0, 0, 1))
    s2 = Part.Plane(V(0, 2, 0), V(0, 1, 0))
    r = s1.intersect(s2)
    return f"{len(r)} curve(s), type {type(r[0]).__name__}"


@check("BSpline surface derivatives getD0..getDN / curvature")
def _():
    s = Part.BSplineSurface()
    s.buildFromPolesMultsKnots(
        [[V(i, j, (i - 1.5) ** 2 * 0.3 + j * 0.1) for j in range(4)] for i in range(4)],
        [4, 4], [4, 4], [0, 1], [0, 1], False, False, 3, 3)
    # getD1/getD2/getD3 are not exposed on surfaces in 1.1; getDN covers every order
    dn = [s.getDN(0.3, 0.4, i, j) for i, j in ((1, 0), (0, 1), (2, 0), (1, 1), (3, 0))]
    k = s.curvature(0.3, 0.4, "Max")
    return f"getDN orders up to 3 ok ({dn[-1]}), kmax={k:.4f}"


@check("Part.makeFilletShape / Shape.makeFillet (OCCT G1 fillet)")
def _():
    r = box.makeFillet(2.0, [top_front_edge(box)])
    return f"valid={r.isValid()}, faces={len(r.Faces)}"


@check("Variable-radius fillet (makeFillet(r1, r2, edges))")
def _():
    r = box.makeFillet(1.0, 3.0, [top_front_edge(box)])
    return f"valid={r.isValid()}, faces={len(r.Faces)}"


@check("Shape.replaceShape (swap a face, keep edges)")
def _():
    r = box.makeFillet(2.0, [top_front_edge(box)])
    fil = [f for f in r.Faces if f.Surface.__class__.__name__ == "Cylinder"][0]
    bs = fil.toNurbs().Faces[0].Surface  # Cylinder.toBSpline() refuses (unbounded surface)
    newf = Part.Face(bs, fil.OuterWire)
    newf.validate()
    u0, u1, v0, v1 = fil.ParameterRange
    if newf.normalAt(0.5, 0.5).dot(fil.normalAt((u0 + u1) / 2, (v0 + v1) / 2)) < 0:
        newf.reverse()
    out = r.replaceShape([(fil, newf)])
    sol = Part.Solid(out.Shells[0])
    return (f"valid solid={sol.isValid()}, volume {sol.Volume:.6f} vs {r.Volume:.6f}; "
            "needs face orientation matched and pcurves added (see DECISIONS D-004)")


@check("Part.Face(surface, wire) keeps edges but adds no pcurves")
def _():
    r = box.makeFillet(2.0, [top_front_edge(box)])
    fil = [f for f in r.Faces if f.Surface.__class__.__name__ == "Cylinder"][0]
    f2 = Part.Face(fil.Surface, fil.OuterWire)
    before = f2.isValid()
    sfe = Part.ShapeFix.Edge()
    for e in f2.Edges:
        sfe.fixAddPCurve(e, f2, False, 1e-7)
        sfe.fixSameParameter(e)
        sfe.fixVertexTolerance(e, f2)
    return f"valid before ShapeFix.Edge={before}, after={f2.isValid()} (edges kept in place)"


@check("Part.GeomPlate (Part.makeFilledFace / GeomPlate)")
def _():
    names = [n for n in dir(Part) if "Plate" in n or "Filled" in n or "Filling" in n]
    edges = Part.makePolygon([V(0, 0, 0), V(5, 0, 0), V(0, 5, 0), V(0, 0, 0)]).Edges
    ff = Part.makeFilledFace(edges)
    return f"Part names: {names}; makeFilledFace valid={ff.isValid()}"


@check("Part.Filling via App document (BRepFill_Filling with G1/G2 orders)")
def _():
    doc = App.newDocument("spike")
    # Surface::Filling feature exposes the BRepFill_Filling constraint orders
    import Surface  # noqa: F401
    b = doc.addObject("Part::Box", "B")
    doc.recompute()
    fl = doc.addObject("Surface::Filling", "F")
    fl.BoundaryEdges = [(b, "Edge1"), (b, "Edge2"), (b, "Edge3"), (b, "Edge4")]
    fl.BoundaryFaces = ["Face1", "Face1", "Face1", "Face1"]
    fl.BoundaryOrder = [1, 1, 1, 1]
    doc.recompute()
    st = fl.Shape.isValid() if not fl.Shape.isNull() else "null"
    App.closeDocument("spike")
    return f"Surface::Filling recompute ok, valid={st}; orders are 0..2 (G0..G2)"


@check("Face splitting (generalFuse / Part.BOPTools.SplitAPI)")
def _():
    from BOPTools import SplitAPI
    f = box.Faces[0]
    tool = Part.makeLine(V(0, 0, 5), V(0, 10, 5))
    r = SplitAPI.slice(f, [Part.Plane(V(0, 0, 5), V(0, 0, 1)).toShape()], "Split")
    gf = f.generalFuse([tool])
    return f"slice -> {len(r.Faces)} faces; generalFuse ok ({len(gf[0].Faces)} faces)"


@check("Sewing (Shape.sewShape / Part.Shell + Part.Solid)")
def _():
    faces = [f.copy() for f in box.Faces]
    sh = Part.Shell(faces)
    sh.sewShape()
    so = Part.Solid(sh)
    return f"solid valid={so.isValid()}, volume={so.Volume:.3f}"


@check("Edge pcurve access (Face.curveOnSurface / Edge.curveOnSurface)")
def _():
    e = top_front_edge(box)
    f = [f for f in box.Faces if any(e.isSame(x) for x in f.Edges)][0]
    c = f.curveOnSurface(e)
    return f"curveOnSurface -> {c[0].__class__.__name__}, range {c[1]:.2f}..{c[2]:.2f}"


@check("Face.isPartOfDomain / Surface.parameter")
def _():
    f = box.Faces[0]
    u, v = f.Surface.parameter(V(0, 5, 5))
    return f"parameter=({u:.2f},{v:.2f}) inDomain={f.isPartOfDomain(u, v)}"


@check("BSplineSurface.buildFromPolesMultsKnots degree 7 / approximate")
def _():
    s = Part.BSplineSurface()
    poles = [[V(i, j, 0.1 * i * j) for j in range(8)] for i in range(8)]
    s.buildFromPolesMultsKnots(poles, [8, 8], [8, 8], [0, 1], [0, 1], False, False, 7, 7)
    s2 = Part.BSplineSurface()
    s2.approximate(Points=[[V(i, j, 0.1 * i * j) for j in range(10)] for i in range(10)], DegMin=3, DegMax=7, Tolerance=1e-6)
    return f"deg7 ok ({s.UDegree},{s.VDegree}); approximate ok ({s2.UDegree},{s2.VDegree})"


@check("Curves workbench (optional)")
def _():
    try:
        import freecad.Curves  # noqa: F401
        return "installed"
    except ImportError:
        return "not installed here; not required (built-in zebra and combs)"


def write_report():
    lines = ["# Phase 0 spike report", "",
             f"FreeCAD {'.'.join(App.Version()[:3])}, OCCT {Part.OCC_VERSION}, Python {sys.version.split()[0]}", "",
             "| API | Result | Notes |", "| --- | --- | --- |"]
    for n, r, note in results:
        lines.append(f"| {n} | {r} | {note.replace('|', '/')} |")
    with open(os.path.join(HERE, "SPIKE_REPORT.md"), "w") as fh:
        fh.write("\n".join(lines) + "\n")
    print("\n".join(lines))


write_report()
