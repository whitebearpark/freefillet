"""Milestone review material: per corpus case, G1 | G2 | G3 side by side.

Run with the FreeCAD GUI (headless works under xvfb-run):
    xvfb-run -a freecad tools/make_review.py
Writes review/<case>_zebra.png, review/<case>_shaded.png and review/<case>.FCStd
(the .FCStd holds parametric G2Fillet objects plus curvature combs on each fillet face).
"""
import os
import sys

import FreeCAD as App
import FreeCADGui as Gui

ROOT = os.environ.get("G2F_ROOT") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import freecad  # noqa: E402

if os.path.join(ROOT, "freecad") not in list(freecad.__path__):
    freecad.__path__.append(os.path.join(ROOT, "freecad"))

import Part  # noqa: E402
from tests.corpus import CASES  # noqa: E402
from freecad.g2fillet.features.fillet_feature import make_g2_fillet  # noqa: E402
from freecad.g2fillet.analysis.comb import make_comb  # noqa: E402
from freecad.g2fillet.analysis.zebra import show_zebra, hide_zebra  # noqa: E402

V = App.Vector
OUT = os.path.join(ROOT, "review")
os.makedirs(OUT, exist_ok=True)

# per case: view direction (camera looks along it) chosen to face the fillet
VIEWS = {
    "box_convex_90": (0.15, 1, -0.6),
    "box_concave_90": (0.15, -1, -0.9),
    "wedge_120": (0.15, -1, 0.1),
    "cylinder_top_convex": (0.3, 0.6, -0.6),
    "cylinder_plate_concave": (0.3, 0.6, -0.5),
    "cone_plate_concave": (0.3, 0.6, -0.5),
    "freeform_top": (0.15, 1, -0.7),
    "freeform_both": (0.15, 1, -0.7),
    # Phase 3: the camera looks at a chain joint / at the end on the curved face
    "chain_rounded_corner": "joint",
    "chain_stadium_loop": "joint",
    "end_on_cylinder": "curved_end",
    "rib_on_cylinder": "curved_end",
    # Phase 4: the camera looks straight at the setback corner's centre
    "corner_box": "corner",
    "corner_prism": "corner",
    "corner_mixed_concave": "corner",
}
CASE_LIST = [c for c in (os.environ.get("G2F_CASES", "").split(",") if os.environ.get("G2F_CASES") else VIEWS)]

log = open(os.path.join(OUT, "review.log"), "w")


def edge_names(shape, edges):
    names = []
    for e in edges:
        for i, x in enumerate(shape.Edges, 1):
            if x.isSame(e):
                names.append(f"Edge{i}")
    return names


def fillet_face_name(obj):
    best, area = None, -1
    for i, f in enumerate(obj.Shape.Faces, 1):
        if "BSpline" in f.Surface.TypeId and f.Area > area and len(f.Edges) <= 4:
            best, area = f"Face{i}", f.Area
    return best


def compose(paths, out):
    """Join images side by side (Qt is always present in the FreeCAD GUI)."""
    from PySide import QtGui
    imgs = [QtGui.QImage(p) for p in paths]
    w = sum(i.width() for i in imgs)
    h = max(i.height() for i in imgs)
    canvas = QtGui.QImage(w, h + 40, QtGui.QImage.Format_RGB32)
    canvas.fill(QtGui.QColor("white"))
    painter = QtGui.QPainter(canvas)
    x = 0
    font = painter.font()
    font.setPointSize(18)
    painter.setFont(font)
    for i, img in enumerate(imgs):
        painter.drawImage(x, 40, img)
        painter.drawText(x + img.width() // 2 - 15, 30, f"G{i + 1}")
        x += img.width()
    painter.end()
    canvas.save(out)
    for p in paths:
        os.remove(p)


def fillet_camera(obj, size):
    """Look straight at the middle of the fillet face, slightly tilted along the edge."""
    face = obj.Shape.getElement(fillet_face_name(obj))
    u0, u1, v0, v1 = face.ParameterRange
    c = face.valueAt(0.5 * (u0 + u1), 0.5 * (v0 + v1))
    n = face.normalAt(0.5 * (u0 + u1), 0.5 * (v0 + v1))
    along = face.Surface.uIso(0.5 * (u0 + u1)) and face.derivative1At(0.5 * (u0 + u1), 0.5 * (v0 + v1))[0]
    along.normalize()
    d = (n * -1.0) + along * 0.35
    d.normalize()
    return c, d, 4.0 * size


def corner_camera(obj, size):
    """Look straight at a setback corner's centre (the vertex shared by its 2n patches)."""
    shape = obj.Shape
    patches = [f for f in shape.Faces if "BSpline" in f.Surface.TypeId and len(f.Edges) == 4]
    best = None
    for v in shape.Vertexes:
        n_on = sum(1 for f in patches if any(w.isSame(v) for w in f.Vertexes))
        if n_on >= 6 and (best is None or n_on > best[1]):
            best = (v, n_on)
    if best is None:
        return fillet_camera(obj, size)
    c = best[0].Point
    f = next(f for f in patches if any(w.isSame(best[0]) for w in f.Vertexes))
    u, v = f.Surface.parameter(c)
    d = f.normalAt(u, v) * -1.0
    d.normalize()
    return c, d, 5.0 * size


def focus_camera(obj, size, kind):
    """Look at a chain joint ("joint"), at the fillet's end on its curved face ("curved_end") or
    at a setback corner ("corner")."""
    if kind == "corner":
        return corner_camera(obj, size)
    shape = obj.Shape
    blends = [f for f in shape.Faces if "BSpline" in f.Surface.TypeId]
    pick = None
    for f in blends:
        for e in f.Edges:
            others = [g for g in shape.ancestorsOfType(e, Part.Face) if not g.isSame(f)]
            if not others:
                continue
            g = others[0]
            if kind == "joint" and "BSpline" in g.Surface.TypeId:
                pick = (e, f, g)
            if kind == "curved_end" and "Cylinder" in g.Surface.TypeId and "Plane" not in g.Surface.TypeId:
                if pick is None or e.Length < pick[0].Length:
                    pick = (e, f, g)
        if pick and kind == "joint":
            break
    if pick is None:
        return fillet_camera(obj, size)
    e, f, g = pick
    c = e.valueAt(0.5 * sum(e.ParameterRange))
    u, v = f.Surface.parameter(c)
    n = f.normalAt(u, v)
    t = e.tangentAt(0.5 * sum(e.ParameterRange))
    side = n.cross(t)  # roughly along the chain / along the fillet
    side.normalize()
    d = n * -1.0 + side * 0.6
    d.normalize()
    return c, d, 6.0 * size


def set_camera(view, cam_spec):
    from pivy import coin
    c, d, height = cam_spec
    view.setViewDirection((d.x, d.y, d.z))
    view.fitAll()
    cam = view.getCameraNode()
    dist = 10.0 * height
    pos = c - d * dist
    cam.position.setValue(coin.SbVec3f(pos.x, pos.y, pos.z))
    cam.focalDistance.setValue(dist)
    if hasattr(cam, "height"):
        cam.height.setValue(height)
    Gui.updateGui()


for case in CASE_LIST:
    try:
        shape, edges, size, _ = CASES[case]()
        doc = App.newDocument(case)
        fillets = []
        for k in (1, 2, 3):
            base = doc.addObject("Part::Feature", f"Base_G{k}")
            base.Shape = shape
            f = make_g2_fillet(base, edge_names(shape, edges), size=size, continuity=f"G{k}", doc=doc)
            f.Label = f"G{k} fillet"
            f.ViewObject.Deviation = 0.02
            f.ViewObject.AngularDeflection = 2.0
            fillets.append(f)
            log.write(f"{case} G{k}: {f.Status} | {f.Continuity_Report}\n")
        doc.recompute()
        view = Gui.ActiveDocument.ActiveView
        spec = VIEWS.get(case)
        cam_spec = focus_camera(fillets[1], size, spec) if isinstance(spec, str) else fillet_camera(fillets[1], size)
        shots = {"shaded": [], "zebra": [], "combs": []}
        for i, f in enumerate(fillets):
            for g in fillets:
                g.ViewObject.Visibility = g is f
            set_camera(view, cam_spec)
            p = os.path.join(OUT, f"_{case}_shaded_{i}.png")
            view.saveImage(p, 700, 520, "White")
            shots["shaded"].append(p)
            show_zebra(f, view, stripes=7)
            Gui.updateGui()
            p = os.path.join(OUT, f"_{case}_zebra_{i}.png")
            view.saveImage(p, 700, 520, "White")
            shots["zebra"].append(p)
            hide_zebra(view)
            f.ViewObject.Visibility = True
            face = fillet_face_name(f)
            comb = None
            if face:
                comb = make_comb([(f, [face])], doc=doc)
                comb.Label = f"{f.Label} comb"
                Gui.updateGui()
            p = os.path.join(OUT, f"_{case}_combs_{i}.png")
            view.saveImage(p, 700, 520, "White")
            shots["combs"].append(p)
            if comb:
                comb.ViewObject.Visibility = False
        for kind, paths in shots.items():
            compose(paths, os.path.join(OUT, f"{case}_{kind}.png"))
        for g in doc.Objects:
            if g.TypeId != "Part::Feature" or not g.Name.startswith("Base"):
                g.ViewObject.Visibility = True
        doc.saveAs(os.path.join(OUT, f"{case}.FCStd"))
        App.closeDocument(doc.Name)
    except Exception:  # noqa: BLE001 - keep going, log the case
        import traceback
        log.write(f"{case}: ERROR\n{traceback.format_exc()}\n")
    log.flush()

log.close()
os._exit(0)
