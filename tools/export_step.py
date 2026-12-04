"""Export each corpus case as STEP: G1 | G2 | G3 bodies side by side, named, and behind
them (+Y) a row of three unfilleted copies (`<case>_plain_for_G<k>`) to fillet in another CAD
system for a side-by-side comparison.

    freecadcmd tools/export_step.py [out_dir]
    (G2F_CASES=a,b exports only those corpus cases)

After writing, every file is read back and the continuity report is run again on the
re-imported fillet faces, so the export itself is verified (STEP stores B-splines exactly,
but tolerances and edge sharing can change on the way).
"""
import os
import sys

ROOT = os.environ.get("G2F_ROOT") or os.getcwd()
sys.path.insert(0, ROOT)
import freecad  # noqa: E402

if os.path.join(ROOT, "freecad") not in list(freecad.__path__):
    freecad.__path__.append(os.path.join(ROOT, "freecad"))

import FreeCAD as App  # noqa: E402
import Part  # noqa: E402
import Import  # noqa: E402

from tests.corpus import CASES  # noqa: E402
from freecad.g2fillet.core.fillet import g2_fillet, _points_on_face  # noqa: E402
from freecad.g2fillet.analysis.continuity import seam_report  # noqa: E402
from freecad.g2fillet.analysis.integrity import export_problems  # noqa: E402

V = App.Vector
OUT = sys.argv[-1] if len(sys.argv) > 1 and not sys.argv[-1].endswith(".py") else os.path.join(ROOT, "review", "step")
os.makedirs(OUT, exist_ok=True)
lines = []
# One radius for every case (easy to match in other CAD); version tag goes in every file name.
EXPORT_RADIUS = float(os.environ.get("G2F_EXPORT_RADIUS", "3"))
VERSION = os.environ.get("G2F_EXPORT_VERSION", "v5")
ONLY = [c for c in os.environ.get("G2F_CASES", "").split(",") if c]  # optional subset of cases
FRONT_Y = 0.0


def check_reimported(path, expected, sizes, fillet_points, joint_points=()):
    """Re-read the STEP file and measure every tangent seam of every fillet face (the faces
    through `fillet_points`; the base solid's own rounded faces are not ours to measure).

    Seams through `joint_points` (chain joints) only need G1: the faces being filleted are
    only G1 there. Returns the worst contact-seam level and the worst joint level per body.
    """
    shape = Part.read(path)
    out = []
    front = [s for s in shape.Solids if s.BoundBox.Center.y < FRONT_Y]
    for solid, k, size in zip(sorted(front, key=lambda s: s.BoundBox.XMin), expected, sizes):
        worst, worst_joint = 9, 9
        for f in solid.Faces:
            if "Plane" in f.Surface.TypeId or f.Area < 1e-6:
                continue
            if not any(f.distToShape(Part.Vertex(p))[0] < 1e-4 for p in fillet_points):
                continue
            for e in f.Edges:
                nbs = [g for g in solid.ancestorsOfType(e, Part.Face) if not g.isSame(f)]
                if not nbs or e.Length < 1e-6:
                    continue
                try:
                    # 0.01 R window: corner patches build up curvature steeply at their seams (D-016)
                    rep = seam_report(nbs[0], f, e, samples=25, ref_radius=size, h=0.01 * size)
                except (ArithmeticError, ValueError):  # incl. numpy LinAlgError
                    continue  # degenerate seam (sharp end edge seen edge-on); not a contact seam
                if rep.g1 < 1.0:  # tangent seams only (skip the sharp end edges)
                    mid = e.valueAt(0.5 * sum(e.ParameterRange))
                    if any((mid - p).Length < 1e-4 for p in joint_points):
                        worst_joint = min(worst_joint, rep.level())
                    else:
                        worst = min(worst, rep.level())
        out.append(worst if worst_joint == 9 else (worst, worst_joint))
    problems = [p for s in shape.Solids for p in export_problems(s)]
    return out, len(shape.Solids), problems


for name, build in CASES.items():
    if ONLY and name not in ONLY:
        continue
    shape, edges, size, expect = build()
    if expect != "ok":
        continue
    size = EXPORT_RADIUS
    gap = shape.BoundBox.XLength * 1.3
    back = shape.BoundBox.YLength * 1.6
    FRONT_Y = shape.BoundBox.YMax + 0.3 * shape.BoundBox.YLength
    doc = App.newDocument(name)
    objs = []
    joint_points, fillet_points = [], []
    for k in (1, 2, 3):
        r = g2_fillet(shape, edges, size, continuity=k)
        if not r.ok:
            lines.append(f"{name} G{k}: FAILED {r.messages}")
            continue
        s = r.shape.copy()
        s.translate(V(gap * (k - 1), 0, 0))
        for ff in r.fillet_faces:
            fillet_points.append(_points_on_face(ff, 1)[0] + V(gap * (k - 1), 0, 0))
            for e in ff.Edges:
                if any(e.isSame(x) for g in r.fillet_faces if not g.isSame(ff) for x in g.Edges):
                    joint_points.append(e.valueAt(0.5 * sum(e.ParameterRange)) + V(gap * (k - 1), 0, 0))
        o = doc.addObject("Part::Feature", f"G{k}")
        o.Label = f"{name}_G{k}"
        o.Shape = s
        objs.append(o)
    for k in (1, 2, 3):
        p = shape.copy()
        p.translate(V(gap * (k - 1), back, 0))
        o = doc.addObject("Part::Feature", f"Plain{k}")
        o.Label = f"{name}_plain_for_G{k}"
        o.Shape = p
        objs.append(o)
    path = os.path.join(OUT, f"{name}_{VERSION}.step")
    Import.export(objs, path)
    levels, nsol, problems = check_reimported(path, [1, 2, 3], [size] * 3, fillet_points, joint_points)
    lines.append(f"{name}: {nsol} bodies, re-imported seam levels G1/G2/G3 -> {levels}"
                 f"{' (contact, chain joint / corner)' if joint_points else ''}, "
                 f"export integrity: {'clean' if not problems else problems}")
    App.closeDocument(doc.Name)

with open(os.path.join(OUT, "export_check.txt"), "w") as fh:
    fh.write("\n".join(lines) + "\n")
print("\n".join(lines))
sys.stdout.flush()
os._exit(0)
