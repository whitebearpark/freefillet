"""Test helpers: exact polynomial-graph faces for known-continuity joins."""
from math import comb

import numpy as np
import FreeCAD as App
import Part

V = App.Vector


def graph_face(coeffs, x0, x1, zlen=4.0):
    """Face y = sum(coeffs[j] * x**j) for x in [x0, x1], extruded along z in [0, zlen].

    Built as an exact Bezier (B-spline) surface: u along x, v along z, so faces built
    with this helper on either side of x = 0 have consistent normals.
    """
    n = max(len(coeffs) - 1, 1)
    # y(t) with x = x0 + (x1 - x0) t, as power series in t
    P = np.polynomial.Polynomial(coeffs)
    yt = P(np.polynomial.Polynomial([x0, x1 - x0]))
    b = list(yt.coef) + [0.0] * (n + 1 - len(yt.coef))
    ctrl_y = [sum(comb(i, k) / comb(n, k) * b[k] for k in range(i + 1)) for i in range(n + 1)]
    ctrl_x = [x0 + (x1 - x0) * i / n for i in range(n + 1)]
    poles = [[V(ctrl_x[i], ctrl_y[i], 0.0), V(ctrl_x[i], ctrl_y[i], zlen)] for i in range(n + 1)]
    s = Part.BSplineSurface()
    s.buildFromPolesMultsKnots(poles, [n + 1, n + 1], [2, 2], [0.0, 1.0], [0.0, 1.0], False, False, n, 1)
    return s.toShape()


def seam_edge(face):
    """The edge of `face` lying on x = 0."""
    for e in face.Edges:
        if all(abs(vx.Point.x) < 1e-9 for vx in e.Vertexes) and e.Length > 1e-6:
            return e
    raise RuntimeError("no seam edge on x = 0")
