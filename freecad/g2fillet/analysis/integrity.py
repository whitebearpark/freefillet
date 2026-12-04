"""Edge-curve consistency: every edge's 2D curve on each face must match its 3D curve.

FreeCAD trusts the 3D curves; other CAD systems (e.g. Fusion) may trim faces with the 2D
curves, so a mismatch here shows up as a wrongly trimmed face after STEP export.
"""


def pcurve_mismatch(shape, samples=40):
    """Largest distance between surface(pcurve(t)) and edge(t), and where it is."""
    worst, where = 0.0, None
    for fi, f in enumerate(shape.Faces):
        for e in f.Edges:
            try:
                c2, a, b = f.curveOnSurface(e)[:3]
            except Exception:  # noqa: BLE001 - planes may carry no stored pcurve
                continue
            for j in range(samples + 1):
                t = a + (b - a) * j / samples
                uv = c2.value(t)
                d = (f.Surface.value(uv.x, uv.y) - e.valueAt(t)).Length
                if d > worst:
                    worst, where = d, (fi, e.Length)
    return worst, where


def max_tolerance(shape):
    """Largest vertex/edge/face tolerance. Above ~1e-3 mm other CAD systems may bend faces to fit."""
    subs = list(shape.Vertexes) + list(shape.Edges) + list(shape.Faces)
    return max((s.Tolerance for s in subs), default=0.0)


MAX_EXPORT_TOL = 1e-3  # mm


def export_problems(shape):
    """Human-readable problems that would hurt a STEP export, or [] if clean."""
    out = []
    tol = max_tolerance(shape)
    if tol > MAX_EXPORT_TOL:
        out.append(f"tolerance {tol:.2g} mm exceeds {MAX_EXPORT_TOL} mm")
    dev, where = pcurve_mismatch(shape, samples=20)
    if dev > MAX_EXPORT_TOL:
        out.append(f"edge 2D/3D curves differ by {dev:.2g} mm (face {where[0]})")
    return out
