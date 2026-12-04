"""Export each corpus case as STEP: G1 | G2 | G3 bodies side by side, named.

    freecadcmd tools/export_step.py [out_dir]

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
from freecad.g2fillet.core.fillet import g2_fillet  # noqa: E402
from freecad.g2fillet.analysis.continuity import seam_report  # noqa: E402

V = App.Vector
OUT = sys.argv[-1] if len(sys.argv) > 1 and not sys.argv[-1].endswith(".py") else os.path.join(ROOT, "review", "step")
os.makedirs(OUT, exist_ok=True)
lines = []


def check_reimported(path, expected, sizes):
    """Re-read the STEP file and measure every tangent seam of every non-planar B-spline face."""
    shape = Part.read(path)
    out = []
    for solid, k, size in zip(sorted(shape.Solids, key=lambda s: s.BoundBox.XMin), expected, sizes):
        worst = 9
        for f in solid.Faces:
            if "BSpline" not in f.Surface.TypeId or f.Area < 1e-6:
                continue
            for e in f.Edges:
                nbs = [g for g in solid.ancestorsOfType(e, Part.Face) if not g.isSame(f)]
                if not nbs or e.Length < 1e-6:
                    continue
                try:
                    rep = seam_report(nbs[0], f, e, samples=25, ref_radius=size)
                except ArithmeticError:
                    continue  # degenerate seam (sharp end edge seen edge-on); not a contact seam
                if rep.g1 < 1.0:  # tangent seams only (skip the sharp end edges)
                    worst = min(worst, rep.level())
        out.append(worst)
    return out, len(shape.Solids)


for name, build in CASES.items():
    shape, edges, size, expect = build()
    if expect != "ok":
        continue
    gap = shape.BoundBox.XLength * 1.3
    doc = App.newDocument(name)
    objs = []
    for k in (1, 2, 3):
        r = g2_fillet(shape, edges, size, continuity=k)
        if not r.ok:
            lines.append(f"{name} G{k}: FAILED {r.messages}")
            continue
        s = r.shape.copy()
        s.translate(V(gap * (k - 1), 0, 0))
        o = doc.addObject("Part::Feature", f"G{k}")
        o.Label = f"{name}_G{k}"
        o.Shape = s
        objs.append(o)
    path = os.path.join(OUT, f"{name}.step")
    Import.export(objs, path)
    levels, nsol = check_reimported(path, [1, 2, 3], [size] * 3)
    lines.append(f"{name}: {nsol} bodies, re-imported seam levels G1/G2/G3 bodies -> {levels}")
    App.closeDocument(doc.Name)

with open(os.path.join(OUT, "export_check.txt"), "w") as fh:
    fh.write("\n".join(lines) + "\n")
print("\n".join(lines))
sys.stdout.flush()
os._exit(0)
