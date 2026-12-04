"""Seam continuity report: G0 gap, G1 angle, G2 curvature and G3 curvature-rate differences.

Usage (headless):
    from freecad.g2fillet.analysis.continuity import seam_report
    rep = seam_report(faceA, faceB, edge, ref_radius=2.0)
    print(rep.summary())
"""
import math
from dataclasses import dataclass, field

import FreeCAD as App

from ..core.section import unit, section_curvature

# Starting tolerances from the project brief (adjustable).
TOLERANCES = {
    "g0_mm": 1e-3,       # largest position gap
    "g1_deg": 0.05,      # largest angle between normals
    "g2_rel": 0.01,      # largest relative normal-curvature difference
    "g3_rel": 0.05,      # largest relative curvature-derivative difference
}


@dataclass
class SeamSample:
    param: float
    point: App.Vector
    gap: float
    angle_deg: float
    kA: float
    kB: float
    dkA: float
    dkB: float
    g2_rel: float
    g3_rel: float


@dataclass
class SeamReport:
    samples: list = field(default_factory=list)
    ref_radius: float = 1.0
    tolerances: dict = field(default_factory=lambda: dict(TOLERANCES))

    def worst(self, attr):
        return max(getattr(s, attr) for s in self.samples) if self.samples else float("nan")

    @property
    def g0(self):
        return self.worst("gap")

    @property
    def g1(self):
        return self.worst("angle_deg")

    @property
    def g2(self):
        return self.worst("g2_rel")

    @property
    def g3(self):
        return self.worst("g3_rel")

    def passes(self):
        t = self.tolerances
        return {
            "G0": self.g0 <= t["g0_mm"],
            "G1": self.g1 <= t["g1_deg"],
            "G2": self.g2 <= t["g2_rel"],
            "G3": self.g3 <= t["g3_rel"],
        }

    def level(self):
        """Highest G-level passed with all lower levels also passing (-1 = not even G0)."""
        lvl = -1
        for i, key in enumerate(["G0", "G1", "G2", "G3"]):
            if self.passes()[key]:
                lvl = i
            else:
                break
        return lvl

    def summary(self):
        p = self.passes()
        return (f"G{self.level()} | gap {self.g0:.2e} mm [{'ok' if p['G0'] else 'FAIL'}] | "
                f"angle {self.g1:.4f} deg [{'ok' if p['G1'] else 'FAIL'}] | "
                f"dk {100 * self.g2:.3f}% [{'ok' if p['G2'] else 'FAIL'}] | "
                f"dk' {100 * self.g3:.3f}% [{'ok' if p['G3'] else 'FAIL'}] | n={len(self.samples)}")

    def as_dict(self):
        return {"level": self.level(), "g0_mm": self.g0, "g1_deg": self.g1, "g2_rel": self.g2,
                "g3_rel": self.g3, "passes": self.passes(), "samples": len(self.samples)}


def _uv(face, p):
    return face.Surface.parameter(p)


def _side_of(face, P, d, step):
    """+1 if moving from P along d stays on `face`, -1 if moving along -d does, 0 if unclear."""
    hits = []
    for s in (1, -1):
        q = P + d * (s * step)
        u, v = face.Surface.parameter(q)
        inside = face.isPartOfDomain(u, v)
        # also require the projected point to be close to the face (not a far periodic copy)
        close = (face.Surface.value(u, v) - q).Length < 10 * step
        hits.append(inside and close)
    if hits[0] and not hits[1]:
        return 1
    if hits[1] and not hits[0]:
        return -1
    return 0


def seam_report(faceA, faceB, edge, samples=50, ref_radius=None, tolerances=None, inset=0.01, h=None):
    """Measure continuity between faceA and faceB along `edge` (an edge lying on both).

    ref_radius sets the curvature scale used to normalise near-zero curvatures (1/ref_radius
    for G2, 1/ref_radius**2 for G3). Pass the fillet size when checking a fillet.
    """
    if ref_radius is None:
        ref_radius = 0.25 * min(faceA.BoundBox.DiagonalLength, faceB.BoundBox.DiagonalLength)
    if h is None:
        h = 0.05 * ref_radius
    kref = 1.0 / ref_radius
    rep = SeamReport(ref_radius=ref_radius, tolerances=dict(tolerances or TOLERANCES))
    t0, t1 = edge.ParameterRange
    for i in range(samples):
        t = t0 + (t1 - t0) * (inset + (1 - 2 * inset) * i / max(samples - 1, 1))
        P = edge.valueAt(t)
        T = unit(edge.tangentAt(t))
        uA, vA = _uv(faceA, P)
        uB, vB = _uv(faceB, P)
        PA = faceA.Surface.value(uA, vA)
        PB = faceB.Surface.value(uB, vB)
        gap = max((PA - P).Length, (PB - P).Length, (PA - PB).Length)
        nA = unit(faceA.normalAt(uA, vA))
        nB = unit(faceB.normalAt(uB, vB))
        angle = math.degrees(math.acos(max(-1.0, min(1.0, nA.dot(nB)))))
        W = unit(T.cross(nA))
        sB = _side_of(faceB, P, W, 0.2 * h)
        sA = _side_of(faceA, P, W, 0.2 * h)
        if sB == 0 and sA != 0:
            sB = -sA
        if sB < 0:
            W = -W
        N = nA
        # frame for face B section: same plane, B's own normal orientation is checked via G1
        a = section_curvature(faceA.Surface, P, T, W, N, (uA, vA), -1, h)
        b = section_curvature(faceB.Surface, P, T, W, N, (uB, vB), +1, h)
        g2 = abs(a["k"] - b["k"]) / max(abs(a["k"]), abs(b["k"]), kref)
        g3 = abs(a["dk"] - b["dk"]) / max(abs(a["dk"]), abs(b["dk"]), kref * kref)
        rep.samples.append(SeamSample(t, P, gap, angle, a["k"], b["k"], a["dk"], b["dk"], g2, g3))
    return rep


def shared_edges(faceA, faceB):
    return [e for e in faceA.Edges if any(e.isSame(x) for x in faceB.Edges)]


def shape_seam_reports(shape, faces_of_interest, **kw):
    """Report every seam between a face in `faces_of_interest` and any neighbour face."""
    out = []
    faces = shape.Faces
    for fi in faces_of_interest:
        for fj in faces:
            if fj.isSame(fi):
                continue
            for e in shared_edges(fi, fj):
                if e.Length < 1e-9:
                    continue
                out.append((fi, fj, e, seam_report(fj, fi, e, **kw)))
    return out
