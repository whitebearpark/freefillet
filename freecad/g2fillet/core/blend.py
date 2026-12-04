"""Curvature-continuous blend cross-sections and the blend surface built from them.

A cross-section is a single Bezier curve between two contact points: degree 3 for G1, and
for G2/G3 degree 2k + 3 (7 or 9), where k is the continuity order. The first k+1 control
points are fixed by face A's position/tangent/curvature/curvature-rate at the contact point,
the last k+1 by face B's. G2/G3 sections carry two more, free, control points in the middle,
placed to make the section as fair as possible (least squared (k+2)-th derivative), which
gives the gentle curvature build-up of Fusion 360's curvature fillet (DECISIONS D-011). Because the k+1 end control points of a Bezier
fix its derivatives up to order k at that end, the section matches each face exactly up
to G<k> at its ends, at every station.

Surface G2 across a seam follows from G1 plus matching normal curvature in one transverse
direction (linkage-curve theorem); our transverse direction is the section direction.
"""
import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

import FreeCAD as App
import Part

from .section import unit, section_curvature

V = App.Vector


@dataclass
class EndData:
    """Contact data for one end of a planar cross-section.

    The section lies in the plane through P with unit normal plane_n. t is the in-plane
    direction tangent to the face, leaving the face into the blend; n is the in-plane
    direction perpendicular to t on the face-normal side. f2/f3 are the 2nd/3rd derivatives
    of the face's planar section written as a graph y(x) (x along t, y along n): a curve
    sharing them matches the face to G2/G3 in that plane.
    """
    P: App.Vector
    t: App.Vector
    n: App.Vector
    plane_n: App.Vector
    f2: float = 0.0
    f3: float = 0.0


def face_end_data(face, P, plane_n, toward, h):
    """EndData for `face` at contact point P, for a section in the plane normal to plane_n.

    toward: a point on the other side of the blend (orients t).
    h: section sampling length, taken inside the face (x <= 0 side).
    """
    u, v = face.Surface.parameter(P)
    P = face.Surface.value(u, v)
    fn = unit(face.normalAt(u, v))
    Np = unit(plane_n)
    t = unit(fn.cross(Np))
    if (toward - P).dot(t) < 0:
        t = -t
    n = unit(Np.cross(t))
    if n.dot(fn) < 0:
        n = -n
    sec = section_curvature(face.Surface, P, Np, t, n, (u, v), -1, h)
    return EndData(P=P, t=t, n=n, plane_n=Np, f2=sec["f2"], f3=sec["f3"])


def _tangent_line_distance(a, b):
    """Distance along a.t to the point closest to the line b.P + r * b.t (the 'corner')."""
    w0 = a.P - b.P
    A, B, C = a.t.dot(a.t), a.t.dot(b.t), b.t.dot(b.t)
    D, E = a.t.dot(w0), b.t.dot(w0)
    den = A * C - B * B
    chord = (b.P - a.P).Length
    if den < 1e-12:
        return 0.5 * chord, 0.5 * chord
    s = (B * E - C * D) / den
    r = (A * E - B * D) / den
    # guard against tangent lines that diverge (very open or inverted sections)
    lo, hi = 0.05 * chord, 2.0 * chord
    return min(max(s, lo), hi), min(max(r, lo), hi)


def _end_controls(e, k, n, d, tau):
    """Control points P0..Pk for one end, in that end's (t, n) frame."""
    X = [d * tau * i / k for i in range(k + 1)]
    Y = [0.0] * (k + 1)
    if k >= 2:
        # y''(0) = n(n-1) Y2 ;  d2y/dx2 = y''/x'^2 with x' = n X1
        Y[2] = e.f2 * n * X[1] ** 2 / (n - 1)
    if k >= 3:
        xp = n * X[1]
        xpp = n * (n - 1) * (X[2] - 2 * X[1])
        ypp = n * (n - 1) * Y[2]
        yppp = (e.f3 * xp ** 4 + 3 * xpp * ypp) / xp
        Y[3] = 3 * Y[2] + yppp / (n * (n - 1) * (n - 2))
    return [e.P + e.t * X[i] + e.n * Y[i] for i in range(k + 1)]


def tension_to_tau(tension):
    """Map the user tension/weight (0..1) to the fraction of the corner distance used."""
    tension = min(max(tension, 0.0), 1.0)
    return 0.2 + 0.8 * tension


# End control spread, as a fraction of the contact-to-contact chord, at tension 0.5.
# Calibrated against Fusion 360's stock G2 ("curvature") fillet sections: best fits 0.320 x chord
# (60 deg wedge) and 0.304 x chord (90 deg box). D-010, D-011.
CHORD_SPREAD_G2 = 0.31


def g3_corner_spread(turn_deg):
    """G3 end spread as a fraction of the corner distance, by turn angle (deg).

    G3 has no Fusion reference. This is a fit of the spread that minimises the section's peak
    curvature (0.56 at 30 deg, 0.54 at 63, 0.50 at 90, 0.43 at 120, 0.30 at 150): the build-up
    is much gentler than G2's while the peak stays at 0.7-1.1 x the G2 peak. D-011.
    """
    t = min(max(turn_deg, 30.0), 160.0)
    return max(0.25, 0.56 - 1.8e-5 * (t - 30.0) ** 2)
FREE_POLES = 2
# A fair section inflects once its end spread passes ~0.75 (G2) / ~0.80 (G3) of the distance to
# the tangent lines' corner, at every turn angle tested (30-150 deg). Cap just below.
CORNER_CAP = {2: 0.70, 3: 0.75}


@lru_cache(maxsize=None)
def _fairness_matrix(n, order):
    """M[i][j] = integral over [0,1] of B_i^(order) * B_j^(order) for degree-n Bernstein basis."""
    t, w = np.polynomial.legendre.leggauss(max(20, n + 4))
    t, w = (t + 1) / 2, w / 2
    D = np.zeros((len(t), n + 1))
    for i in range(n + 1):
        c = np.zeros(n + 1)
        c[i] = 1.0
        for _ in range(order):
            c = (len(c) - 1) * (c[1:] - c[:-1])
        m = len(c) - 1
        D[:, i] = sum(c[j] * math.comb(m, j) * t ** j * (1 - t) ** (m - j) for j in range(m + 1))
    return D.T @ (w[:, None] * D)


def _fair_middle(pa, pb, n, order):
    """Full pole list: fixed ends pa (P0..Pk) and pb (reversed end), free middle poles least-energy."""
    fixed = pa + list(reversed(pb))
    k1 = len(pa)
    fixed_idx = list(range(k1)) + list(range(n + 1 - len(pb), n + 1))
    free_idx = [i for i in range(n + 1) if i not in fixed_idx]
    M = _fairness_matrix(n, order)
    X = np.array([[p.x, p.y, p.z] for p in fixed])
    free = -np.linalg.solve(M[np.ix_(free_idx, free_idx)], M[np.ix_(free_idx, fixed_idx)] @ X)
    out = [None] * (n + 1)
    for i, p in zip(fixed_idx, fixed):
        out[i] = p
    for i, row in zip(free_idx, free):
        out[i] = App.Vector(*row)
    return out


def section_poles(a, b, k, tension=0.5):
    """Bezier control points (list of n+1 vectors) for a G<k> section from end a to end b."""
    if k not in (1, 2, 3):
        raise ValueError("continuity must be 1, 2 or 3")
    da, db = _tangent_line_distance(a, b)
    tau = tension_to_tau(tension)
    if k == 1:
        n = 3
        return _end_controls(a, k, n, da, tau) + list(reversed(_end_controls(b, k, n, db, tau)))
    n = 2 * k + 1 + FREE_POLES
    scale = tau / tension_to_tau(0.5)  # tension 0.5 -> calibrated spread
    cap = CORNER_CAP[k]  # short of where the fair section would inflect
    if k == 2:
        spread = CHORD_SPREAD_G2 * scale * (b.P - a.P).Length
        ta, tb = min(spread, cap * da) / da, min(spread, cap * db) / db
    else:
        turn = math.degrees(math.acos(max(-1.0, min(1.0, -a.t.dot(b.t)))))
        f = min(g3_corner_spread(turn) * scale, cap)
        ta = tb = f
    pa = _end_controls(a, k, n, da, ta)
    pb = _end_controls(b, k, n, db, tb)
    return _fair_middle(pa, pb, n, k + 2)


def build_blend_surface(rows, params, periodic=False, tangents=None):
    """B-spline surface through a list of sections (each a list of n+1 poles).

    u runs along the blend (interpolated, cubic), v across (the exact Bezier sections).
    Every section with parameter params[i] is reproduced exactly as the iso-curve u = params[i].
    tangents: optional {section index: [d pole / du for each pole]}, used at chain joints so
    two neighbouring blends share their u-derivative there (C1, hence G1, across the joint).
    """
    nsec = len(rows)
    npole = len(rows[0])
    curves = []
    for j in range(npole):
        pts = [rows[i][j] for i in range(nsec)]
        c = Part.BSplineCurve()
        if periodic:
            c.interpolate(Points=pts, Parameters=list(params) + [params[0] + 1.0], PeriodicFlag=True)
        elif tangents:
            tan = [tangents[i][j] if i in tangents else V(0, 0, 0) for i in range(nsec)]
            c.interpolate(Points=pts, Parameters=list(params), Tangents=tan,
                          TangentFlags=[i in tangents for i in range(nsec)], Scale=False)
        else:
            c.interpolate(Points=pts, Parameters=list(params))
        curves.append(c)
    knots = curves[0].getKnots()
    mults = curves[0].getMultiplicities()
    for c in curves[1:]:
        if c.NbPoles != curves[0].NbPoles or any(abs(x - y) > 1e-12 for x, y in zip(c.getKnots(), knots)):
            raise RuntimeError("row interpolants do not share a knot vector")
    poles = [[curves[j].getPole(i + 1) for j in range(npole)] for i in range(curves[0].NbPoles)]
    deg_v = npole - 1
    s = Part.BSplineSurface()
    s.buildFromPolesMultsKnots(poles, mults, [deg_v + 1, deg_v + 1], knots, [0.0, 1.0],
                               periodic, False, curves[0].Degree, deg_v)
    return s
