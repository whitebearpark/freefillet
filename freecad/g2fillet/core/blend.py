"""Curvature-continuous blend cross-sections and the blend surface built from them.

A cross-section is a single Bezier curve of degree n = 2k + 1 between two contact points,
where k is the continuity order (G1 -> cubic, G2 -> quintic, G3 -> septic). The first k+1
control points are fixed by face A's position/tangent/curvature/curvature-rate at the
contact point, the last k+1 by face B's. Because the k+1 end control points of a Bezier
fix its derivatives up to order k at that end, the section matches each face exactly up
to G<k> at its ends, at every station.

Surface G2 across a seam follows from G1 plus matching normal curvature in one transverse
direction (linkage-curve theorem); our transverse direction is the section direction.
"""
import math
from dataclasses import dataclass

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


# Fraction of the contact-to-contact chord used for the end control spread at tension 0.5.
# Calibrated against Fusion 360's stock G2 ("curvature") fillet: its section curvature profile
# matches ours with a spread of 0.42 x chord on both a 90 deg box edge (0.424) and a shallow
# cone/plate turn (0.414). See DECISIONS D-010.
CHORD_SPREAD = 0.424


def section_poles(a, b, k, tension=0.5):
    """Bezier control points (list of n+1 vectors) for a G<k> section from end a to end b."""
    if k not in (1, 2, 3):
        raise ValueError("continuity must be 1, 2 or 3")
    n = 2 * k + 1
    da, db = _tangent_line_distance(a, b)
    tau = tension_to_tau(tension)
    if k >= 2:
        # spread proportional to the chord, never past the tangent lines' corner
        spread = CHORD_SPREAD * (tau / tension_to_tau(0.5)) * (b.P - a.P).Length
        ta, tb = min(spread, 0.98 * da) / da, min(spread, 0.98 * db) / db
    else:
        ta = tb = tau
    pa = _end_controls(a, k, n, da, ta)
    pb = _end_controls(b, k, n, db, tb)
    return pa + list(reversed(pb))


def build_blend_surface(rows, params, periodic=False):
    """B-spline surface through a list of sections (each a list of n+1 poles).

    u runs along the blend (interpolated, cubic), v across (the exact Bezier sections).
    Every section with parameter params[i] is reproduced exactly as the iso-curve u = params[i].
    """
    nsec = len(rows)
    npole = len(rows[0])
    curves = []
    for j in range(npole):
        pts = [rows[i][j] for i in range(nsec)]
        c = Part.BSplineCurve()
        if periodic:
            c.interpolate(Points=pts, Parameters=list(params) + [params[0] + 1.0], PeriodicFlag=True)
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
