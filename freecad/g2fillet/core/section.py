"""Local cross-section analysis of a surface next to a seam.

Everything here is pure geometry (no document, no GUI) so it can be reused by the
continuity report, the fillet builder and, later, the G2/G3 loft.

Conventions
-----------
At a seam point P with unit seam tangent T we use a right-handed local frame:
    W  unit direction across the seam, in the tangent plane, pointing from face A to face B
    N  unit surface normal of face A (orientation-aware), so T, W, N are orthogonal
The cross-section of a face is the curve where it meets the plane through P normal to T.
In that plane the section is written as a graph y(x), x along W and y along N.
Face A lives at x <= 0, face B at x >= 0.
"""
import math

import numpy as np
import FreeCAD as App

V = App.Vector


def unit(v):
    L = v.Length
    if L < 1e-300:
        raise ValueError("zero-length vector")
    return v * (1.0 / L)


def surface_point_on_section(surf, P, T, W, x, uv_start, iters=30, tol=1e-13):
    """Solve for (u, v) with (S - P).T = 0 and (S - P).W = x. Newton, warm-started."""
    u, v = uv_start
    for _ in range(iters):
        p = surf.value(u, v)
        su = surf.getDN(u, v, 1, 0)
        sv = surf.getDN(u, v, 0, 1)
        d = p - P
        f1 = d.dot(T)
        f2 = d.dot(W) - x
        a, b, c, e = su.dot(T), sv.dot(T), su.dot(W), sv.dot(W)
        det = a * e - b * c
        if abs(det) < 1e-300:
            raise ArithmeticError("singular section Jacobian")
        du = (f1 * e - b * f2) / det
        dv = (a * f2 - c * f1) / det
        u -= du
        v -= dv
        if abs(f1) < tol and abs(f2) < tol:
            break
    return u, v


def graph_jet(xs, ys, degree=6):
    """Least-squares polynomial fit y(x); returns (f1, f2, f3) = y', y'', y''' at x = 0."""
    xs = np.asarray(xs)
    ys = np.asarray(ys)
    scale = max(abs(xs).max(), 1e-300)
    t = xs / scale
    coeffs = np.polynomial.polynomial.polyfit(t, ys, degree)
    f1 = coeffs[1] / scale
    f2 = 2.0 * coeffs[2] / scale ** 2
    f3 = 6.0 * coeffs[3] / scale ** 3
    return f1, f2, f3


def curvature_from_jet(f1, f2, f3):
    """Signed curvature and its arc-length derivative of a graph y(x) at x = 0."""
    q = 1.0 + f1 * f1
    k = f2 / q ** 1.5
    dk_dx = (f3 * q - 3.0 * f1 * f2 * f2) / q ** 3
    dk_ds = dk_dx / math.sqrt(q)
    return k, dk_ds


def section_curvature(surf, P, T, W, N, uv, side, h, npts=21, degree=6):
    """Curvature and curvature derivative of the cross-section of `surf` at P.

    side = -1 samples x in [-h, 0] (face A), +1 samples x in [0, h] (face B).
    Returns dict(k, dk, slope) in the (W, N) graph frame; slope = y'(0).
    """
    xs, ys = [], []
    uv_cur = uv
    for i in range(npts):
        x = side * h * i / (npts - 1)
        uv_cur = surface_point_on_section(surf, P, T, W, x, uv_cur)
        p = surf.value(*uv_cur)
        xs.append((p - P).dot(W))
        ys.append((p - P).dot(N))
    f1, f2, f3 = graph_jet(xs, ys, degree)
    k, dk = curvature_from_jet(f1, f2, f3)
    return {"k": k, "dk": dk, "slope": f1, "f2": f2, "f3": f3}


def normal_curvature(surf, u, v, direction, normal):
    """Analytic normal curvature of surf at (u, v) in a tangent `direction`, signed by `normal`."""
    su = surf.getDN(u, v, 1, 0)
    sv = surf.getDN(u, v, 0, 1)
    suu = surf.getDN(u, v, 2, 0)
    suv = surf.getDN(u, v, 1, 1)
    svv = surf.getDN(u, v, 0, 2)
    E, F, G = su.dot(su), su.dot(sv), sv.dot(sv)
    # express direction = a*su + b*sv (least squares in the tangent plane)
    du, dv = direction.dot(su), direction.dot(sv)
    det = E * G - F * F
    a = (G * du - F * dv) / det
    b = (E * dv - F * du) / det
    L, M, Nn = suu.dot(normal), suv.dot(normal), svv.dot(normal)
    I = a * a * E + 2 * a * b * F + b * b * G
    II = a * a * L + 2 * a * b * M + b * b * Nn
    return II / I
