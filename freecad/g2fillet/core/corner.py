"""Setback corner: the region where several edge fillets meet at a vertex (Phase 4, D-016).

Each edge fillet stops at a setback section (a plane normal to its edge, 2R from the vertex by
default, as in Fusion 360). The hole left between the n setback sections and the n faces at
the vertex is a 2n-sided region: sides alternate between a fillet's setback section and a
*trim curve* on a face, which joins the ends of the two contact lines on that face.

The region is split like Fusion's corner: a centre point C, the midpoint M of every side and
one four-sided tensor Bezier patch per (fillet, face) pair, with corners C, M_fillet, V, M_face
(V is the contact point where that fillet's section meets that face's trim curve). In a patch
(u, v): u = 1 is the half section (v from M_fillet to V), v = 1 the half trim curve (u from
M_face to V), v = 0 the spoke C -> M_fillet and u = 0 the spoke C -> M_face.

Outer sides are exact G<k>:
- fillet side: the last k+1 pole rows are the fillet surface continued past its setback,
  S(u, v) = F(s_b - alpha(v) (1 - u), w(v)) to order k. alpha(v) (the speed into the corner)
  is even about the section middle, a_V at the contact ends and a_M in the middle, so the two
  halves of a section stay C-infinity across the spoke there;
- face side (planar faces): the trim curve is the boundary row and the next k rows lie in the
  face's plane (zero normal curvature across, to order k).
The trim curve is the order-k continuation of both contact lines (it must be, for the patch
corner at V to satisfy both sides), with two free fair middle poles, like a section (D-011).

Inner spokes are shared pole rows (C0 exact). Tangent-plane continuity across them is held by
a stiff least-squares penalty (around the valence-2n centre, parametric C1 is impossible;
the penalty uses the regular-fan relation e(i-1) + e(i+1) = 2 cos(pi/n) e(i)), plus a weaker
penalty on the matching second-order (G2) relation, and the patches minimise a third-order thin-plate
energy. One linear solve; measured inner seams are ~0.01 deg (Fusion's own: 0.25-0.4 deg).
"""
import math
from dataclasses import dataclass, field
from functools import lru_cache

import numpy as np

import FreeCAD as App

V = App.Vector

# Calibration on the Fusion 360 R3 box corner (tests/reference/fusion, D-016).
TRIM_SPREAD = 0.31     # trim end spread / trim chord (same as a G2 section's, CHORD_SPREAD_G2)
MIDDLE_SPEED = 1.19    # speed into the corner at the section middle / |M - centroid of side mids|
INNER_G1_WEIGHT = 1e8  # spoke tangent-plane penalty (relative to the fairness energy)
INNER_G2_WEIGHT = 1e3  # spoke G2-relation penalty (refitted, see G2_PASSES)
LAMBDA_POWER = 3       # fan-relation weight (1 - t)^p: full at the centre, zero at the boundary
G2_PASSES = 4          # alternating refits of the free terms in the spoke G2 relation


class CornerError(Exception):
    pass


# ---------------------------------------------------------------- Bernstein helpers

def _vec(p):
    return np.array([p.x, p.y, p.z], dtype=float)


def _V(a):
    return V(float(a[0]), float(a[1]), float(a[2]))


@lru_cache(maxsize=None)
def _bern_coef(n):
    return np.array([math.comb(n, i) for i in range(n + 1)], dtype=float)


def bernstein(n, t, d=0):
    """Values of the d-th derivative of the n+1 degree-n Bernstein polynomials at t."""
    out = np.zeros(n + 1)
    if d > n:
        return out
    m = n - d
    base = _bern_coef(m) * np.array([t ** j * (1 - t) ** (m - j) for j in range(m + 1)])
    for k in range(d + 1):
        c = (-1) ** (d - k) * math.comb(d, k)
        out[k:k + m + 1] += c * base
    return out * (math.factorial(n) / math.factorial(m))


def elevate(poles, r):
    """Degree elevation of a Bezier (array (n+1, dim)) by r."""
    P = np.asarray(poles, dtype=float)
    n = len(P) - 1
    out = np.zeros((n + r + 1,) + P.shape[1:])
    for i in range(n + r + 1):
        for j in range(max(0, i - r), min(n, i) + 1):
            out[i] += math.comb(n, j) * math.comb(r, i - j) / math.comb(n + r, i) * P[j]
    return out


def product(a, b):
    """Bezier product: scalar Bezier a (p+1,) times vector Bezier b (q+1, dim)."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    p, q = len(a) - 1, len(b) - 1
    out = np.zeros((p + q + 1,) + b.shape[1:])
    for i in range(p + 1):
        for j in range(q + 1):
            out[i + j] += math.comb(p, i) * math.comb(q, j) / math.comb(p + q, i + j) * a[i] * b[j]
    return out


def subdivide(poles, t=0.5):
    """de Casteljau split: (left, right) control polygons."""
    pts = np.asarray(poles, dtype=float)
    left, right = [pts[0]], [pts[-1]]
    while len(pts) > 1:
        pts = pts[:-1] * (1 - t) + pts[1:] * t
        left.append(pts[0])
        right.append(pts[-1])
    return np.array(left), np.array(right[::-1])


def bezier_value(poles, t):
    P = np.asarray(poles, dtype=float)
    return bernstein(len(P) - 1, t) @ P


def _end_rows_from_derivs(derivs, n):
    """Bezier poles P[n], P[n-1], ..., P[n-k] (as a list) whose derivatives at t = 1 are derivs[m].

    derivs[0] is the end point (array), derivs[m] the m-th derivative there.
    """
    rows = [np.asarray(derivs[0], dtype=float)]
    for m in range(1, len(derivs)):
        # d^m/dt^m at t=1 = n!/(n-m)! * sum_i (-1)^i C(m,i) P[n-i]
        s = np.asarray(derivs[m], dtype=float) * (math.factorial(n - m) / math.factorial(n))
        acc = s.copy()
        for i in range(m):
            acc -= (-1) ** i * math.comb(m, i) * rows[i]
        rows.append(acc / ((-1) ** m))
    return rows


def _fair_curve(start, end, n, order):
    """Degree-n Bezier with fixed end rows start = [P0, P1, ..] and end = [Pn, Pn-1, ..] and the
    remaining middle poles minimising the integral of |r^(order)|^2."""
    k1, k2 = len(start), len(end)
    fixed_idx = list(range(k1)) + list(range(n + 1 - k2, n + 1))
    fixed = np.array(list(start) + list(end[::-1]))
    free_idx = [i for i in range(n + 1) if i not in fixed_idx]
    M = _fairness_matrix(n, order)
    out = np.zeros((n + 1, 3))
    out[fixed_idx] = fixed
    if free_idx:
        out[free_idx] = -np.linalg.solve(M[np.ix_(free_idx, free_idx)], M[np.ix_(free_idx, fixed_idx)] @ fixed)
    return out


@lru_cache(maxsize=None)
def _fairness_matrix(n, order):
    t, w = np.polynomial.legendre.leggauss(max(20, n + 4))
    t, w = (t + 1) / 2, w / 2
    D = np.array([bernstein(n, x, order) for x in t])
    return D.T @ (w[:, None] * D)


# ---------------------------------------------------------------- data

@dataclass
class Arrival:
    """One edge fillet arriving at the corner, described at its setback section.

    rows[0]: section poles (degree d), from the contact on face_a to the contact on face_b.
    rows[m]: poles of the m-th derivative of the fillet surface with respect to its along
             parameter, at the setback, taken pointing AWAY from the corner (into the fillet).
    """
    rows: list
    face_a: int
    face_b: int


@dataclass
class CornerFace:
    origin: object  # App.Vector on the plane
    normal: object  # App.Vector, unit


@dataclass
class Patch:
    arrival: int
    face: int
    poles: np.ndarray  # (nu+1, nv+1, 3)


@dataclass
class CornerResult:
    patches: list = field(default_factory=list)
    trims: dict = field(default_factory=dict)      # face index -> full trim curve poles (V_a -> V_b)
    trim_ends: dict = field(default_factory=dict)  # face index -> (arrival at t=0, arrival at t=1)
    centre: object = None
    k: int = 2
    nu: int = 0
    nv: int = 0


# ---------------------------------------------------------------- solve

def corner_patches(arrivals, faces, k=2, trim_spread=TRIM_SPREAD, middle_speed=MIDDLE_SPEED):
    """Fill the setback corner: one G<k> Bezier patch per (arrival, face) pair.

    arrivals: list of Arrival (n >= 3), faces: list of CornerFace (planar faces at the vertex).
    """
    n_arr = len(arrivals)
    if n_arr < 3:
        raise CornerError("a setback corner needs at least three fillets")
    if k not in (1, 2, 3):
        raise CornerError("continuity must be 1, 2 or 3")
    users = {}
    for i, a in enumerate(arrivals):
        if len(a.rows) < k + 1:
            raise CornerError("fillet derivative rows missing")
        for f in (a.face_a, a.face_b):
            users.setdefault(f, []).append(i)
    if any(len(u) != 2 for u in users.values()) or len(users) != n_arr:
        raise CornerError("the faces at the corner do not form a ring between the fillets")

    rows = [[np.array([_vec(p) for p in r]) for r in a.rows[:k + 1]] for a in arrivals]
    d = len(rows[0][0]) - 1
    contact = {}  # (arrival, face) -> (point, F_s .. at that contact as arrays)
    for i, a in enumerate(arrivals):
        for f, idx in ((a.face_a, 0), (a.face_b, -1)):
            contact[(i, f)] = [r[idx] for r in rows[i]]
    # trim chords and speeds
    chord = {f: np.linalg.norm(contact[(u[0], f)][0] - contact[(u[1], f)][0]) for f, u in users.items()}
    nu = 2 * k + 3 if k > 1 else 5  # trim/u degree: k+1 fixed poles at each end + 2 free
    nv = d + 2 * k                  # section degree times alpha(v)^k (alpha quadratic)
    mids = []
    for i in range(n_arr):
        mids.append(bezier_value(rows[i][0], 0.5))
    for f, (i, j) in users.items():
        mids.append(0.5 * (contact[(i, f)][0] + contact[(j, f)][0]))
    centroid = np.mean(mids, axis=0)
    a_V, a_M = [], []
    for i, a in enumerate(arrivals):
        fs = [np.linalg.norm(contact[(i, f)][1]) for f in (a.face_a, a.face_b)]
        spread = trim_spread * 0.5 * (chord[a.face_a] + chord[a.face_b])
        a_V.append(nu * spread / (4.0 * 0.5 * (fs[0] + fs[1])))
        Mi = bezier_value(rows[i][0], 0.5)
        a_M.append(middle_speed * np.linalg.norm(Mi - centroid) / np.linalg.norm(bezier_value(rows[i][1], 0.5)))

    # --- trim curves (full, from the contact of users[f][0] to that of users[f][1])
    res = CornerResult(k=k, nu=nu, nv=nv)
    for f, (i, j) in users.items():
        # In patch (arr, f) the trim half runs u = 0 (M_f) -> 1 (V), with tau = (1 - u) / 2 at the
        # t = 0 end and tau = (1 + u) / 2 at the t = 1 end, and d^m/du^m = a_V^m F^(m) there (the
        # fillet continued into the corner at speed a_V). Seen from either end, reflected so the
        # end is at t = 1, the derivatives are 2^m a_V^m F^(m).
        ends = [_end_rows_from_derivs([contact[(arr, f)][0]] + [(2.0 * a_V[arr]) ** m * contact[(arr, f)][m]
                                                                 for m in range(1, k + 1)], nu)
                for arr in (i, j)]
        res.trims[f] = _fair_curve(ends[0], ends[1], nu, k + 2)
        res.trim_ends[f] = (i, j)

    # --- unknowns: each pole is const + A @ z
    nvar = [0]

    def var3():
        idx = nvar[0]
        nvar[0] += 3
        return ("v3", idx)

    def varplane(f):
        idx = nvar[0]
        nvar[0] += 2
        return ("pl", idx, f)

    centre = var3()
    fmid = {i: [None] * (nu + 1) for i in range(n_arr)}  # spoke C -> M_i: patch row v = 0
    tmid = {f: [None] * (nv + 1) for f in users}          # spoke C -> M_f: patch column u = 0
    plane_frame = {}
    for f, cf in enumerate(faces):
        nrm = _vec(cf.normal) / np.linalg.norm(_vec(cf.normal))
        e1 = np.cross(nrm, [1.0, 0, 0]) if abs(nrm[0]) < 0.9 else np.cross(nrm, [0, 1.0, 0])
        e1 /= np.linalg.norm(e1)
        plane_frame[f] = (_vec(cf.origin), e1, np.cross(nrm, e1), nrm)

    grids = {}
    for i, a in enumerate(arrivals):
        for f in (a.face_a, a.face_b):
            g = [[None] * (nv + 1) for _ in range(nu + 1)]
            # fillet side rows (u = nu .. nu-k), each a Bezier in v of degree nv
            sec_rows = []
            for m in range(k + 1):
                L, R = subdivide(rows[i][m])
                half = L[::-1] if f == a.face_a else R  # from M (v=0) to the contact on f (v=1)
                sec_rows.append(half)
            # alpha(v) = a_M + (a_V - a_M) v^2 as a quadratic Bezier: [a_M, a_M, a_V]
            alpha = np.array([a_M[i], a_M[i], a_V[i]])
            derivs = []  # m-th u-derivative at u = 1, as degree-nv Beziers in v
            am = np.array([1.0])
            for m in range(k + 1):
                b = product(am, sec_rows[m])
                derivs.append(elevate(b, nv - (len(b) - 1)))
                am = product(am, alpha[:, None])[:, 0]
            # per v: rows at u = nu .. nu - k
            for v in range(nv + 1):
                col = _end_rows_from_derivs([derivs[m][v] for m in range(k + 1)], nu)
                for r in range(k + 1):
                    g[nu - r][v] = ("fx", col[r])
            # trim side: v = nv row is the trim half from M_f (u=0) to V (u=1)
            ti, tj = res.trim_ends[f]
            L, R = subdivide(res.trims[f])
            half = L[::-1] if ti == i else R
            for u in range(nu + 1):
                if g[u][nv] is None:
                    g[u][nv] = ("fx", half[u])
            # next k rows on the face plane
            for u in range(nu - k):
                for r in range(1, k + 1):
                    if u == 0:
                        if tmid[f][nv - r] is None:
                            tmid[f][nv - r] = varplane(f)
                        g[u][nv - r] = tmid[f][nv - r]
                    else:
                        g[u][nv - r] = varplane(f)
            # spokes
            for u in range(nu + 1):
                if g[u][0] is None:
                    if fmid[i][u] is None:
                        fmid[i][u] = var3()
                    g[u][0] = fmid[i][u]
            for v in range(nv + 1):
                if g[0][v] is None:
                    if tmid[f][v] is None:
                        tmid[f][v] = var3()
                    g[0][v] = tmid[f][v]
            g[0][0] = centre
            for u in range(1, nu + 1):
                for v in range(1, nv + 1):
                    if g[u][v] is None:
                        g[u][v] = var3()
            grids[(i, f)] = g
    # shared fixed poles must agree (fillet-side rows meet the spoke C -> M_i at v = 0)
    keys = list(grids)
    NV = nvar[0]
    npole = (nu + 1) * (nv + 1)
    Amat = np.zeros((len(keys), npole, 3, NV))
    bvec = np.zeros((len(keys), npole, 3))
    for pi, key in enumerate(keys):
        g = grids[key]
        for u in range(nu + 1):
            for v in range(nv + 1):
                s = g[u][v]
                q = u * (nv + 1) + v
                if s[0] == "fx":
                    bvec[pi, q] = s[1]
                elif s[0] == "v3":
                    Amat[pi, q, :, s[1]:s[1] + 3] = np.eye(3)
                else:
                    O, e1, e2, _ = plane_frame[s[2]]
                    bvec[pi, q] = O
                    Amat[pi, q, :, s[1]] = e1
                    Amat[pi, q, :, s[1] + 1] = e2
    # spoke rows that the fillet side fixes are stored as fixed in one patch and var in its
    # mirror partner only if not yet fixed: make them consistent by construction (fixed wins)
    _sync_fixed_spokes(grids, keys, Amat, bvec, nu, nv)

    pidx = {key: pi for pi, key in enumerate(keys)}
    blocks = []  # list of (weight, [(patch, coefficient vector over poles)])

    def coeffs(u, v, du, dv):
        return np.outer(bernstein(nu, u, du), bernstein(nv, v, dv)).reshape(-1)

    # fairness: third order thin plate, Gauss 10 x 10
    gt, gw = np.polynomial.legendre.leggauss(10)
    gt, gw = (gt + 1) / 2, gw / 2
    terms = [(3, 0, 1.0), (2, 1, 3.0), (1, 2, 3.0), (0, 3, 1.0)]
    for key in keys:
        for a_, ta in enumerate(gt):
            for b_, tb in enumerate(gt):
                for du, dv, m in terms:
                    blocks.append((math.sqrt(gw[a_] * gw[b_] * m), [(pidx[key], coeffs(ta, tb, du, dv))]))
    lam0 = 2.0 * math.cos(math.pi / n_arr)
    ts = [(q + 0.5) / 24 for q in range(24)]
    w1, w2 = math.sqrt(INNER_G1_WEIGHT / 24), math.sqrt(INNER_G2_WEIGHT / 24)
    # spoke samples: (p1, p2, derivative selectors) with A = p1, B = p2, t along the spoke, a/b
    # across it. G1: c_A + c_B = lam E. G2 (from B(t, b) = A(t + lam b + ..., -b + ...)):
    # B_bb - A_aa - lam^2 A_tt + 2 lam A_ta = mu E + nu c_A, with mu, nu free per sample; they
    # are refitted from the current solution and the solve repeated (alternating least squares).
    spokes = []
    for i, a in enumerate(arrivals):  # spoke C -> M_i: v = 0 of patches (i, face_a), (i, face_b)
        p1, p2 = pidx[(i, a.face_a)], pidx[(i, a.face_b)]
        for t in ts:
            spokes.append((p1, p2, lam0 * (1 - t) ** LAMBDA_POWER, lambda du, dv, t=t: coeffs(t, 0, du, dv), t))
    for f, (i, j) in users.items():  # spoke C -> M_f: u = 0 of patches (i, f), (j, f)
        p1, p2 = pidx[(i, f)], pidx[(j, f)]
        for t in ts:
            spokes.append((p1, p2, lam0 * (1 - t) ** LAMBDA_POWER, lambda du, dv, t=t: coeffs(0, t, dv, du), t))
    # d(along, across) -> coefficient vector; for u = 0 spokes the lambda swaps the roles
    C_fair = np.zeros((len(keys), len(blocks), npole))
    for r, (w, parts) in enumerate(blocks):
        for p, c in parts:
            C_fair[p, r] += w * c

    def solve(munu):
        rows = []
        for q, (p1, p2, lam, d, t) in enumerate(spokes):
            E, cA, cB = d(1, 0), d(0, 1), None
            rows.append((w1, [(p1, cA), (p2, d(0, 1)), (p1, -lam * E)]))
            mu, nu_ = munu[q]
            # faded out at the centre, where the fixed fan relation leaves the G2 terms inconsistent
            rows.append((w2 * t, [(p2, d(0, 2)), (p1, -d(0, 2)), (p1, -lam * lam * d(2, 0)), (p1, 2.0 * lam * d(1, 1)),
                              (p1, -mu * E), (p1, -nu_ * cA)]))
        C = np.zeros((len(keys), len(rows), npole))
        for r, (w, parts) in enumerate(rows):
            for p, c in parts:
                C[p, r] += w * c
        C = np.concatenate([C_fair, C], axis=1)
        H = np.zeros((NV, NV))
        g_ = np.zeros(NV)
        for ax in range(3):
            rows_M = sum(C[p] @ Amat[p, :, ax, :] for p in range(len(keys)))
            rhs = sum(C[p] @ bvec[p, :, ax] for p in range(len(keys)))
            H += rows_M.T @ rows_M
            g_ += rows_M.T @ rhs
        z = np.linalg.solve(H + 1e-12 * np.trace(H) / NV * np.eye(NV), -g_)
        return [(np.einsum("qak,k->qa", Amat[pi], z) + bvec[pi]) for pi in range(len(keys))]

    munu = [(0.0, 0.0)] * len(spokes)
    for _ in range(G2_PASSES):
        P = solve(munu)
        munu = []
        for p1, p2, lam, d, _ in spokes:
            E, cA = d(1, 0) @ P[p1], d(0, 1) @ P[p1]
            R = d(0, 2) @ P[p2] - d(0, 2) @ P[p1] - lam * lam * (d(2, 0) @ P[p1]) + 2.0 * lam * (d(1, 1) @ P[p1])
            sol = np.linalg.lstsq(np.stack([E, cA], axis=1), R, rcond=None)[0]
            munu.append((float(sol[0]), float(sol[1])))
    P = solve(munu)
    for key in keys:
        res.patches.append(Patch(key[0], key[1], P[pidx[key]].reshape(nu + 1, nv + 1, 3)))
    res.centre = _V(res.patches[0].poles[0, 0])
    return res


def _sync_fixed_spokes(grids, keys, Amat, bvec, nu, nv):
    """Spoke poles fixed by the fillet side in one patch must be fixed in its mirror partner too.

    Both partners compute the same values (two halves of one section), so the fixed value of
    the first patch is copied into the other wherever the other still has a variable there.
    """
    for pi, key in enumerate(keys):
        for pj, other in enumerate(keys):
            if pj <= pi:
                continue
            gi, gj = grids[key], grids[other]
            pairs = []
            if key[0] == other[0]:  # same arrival: spoke v = 0
                pairs = [((u, 0), (u, 0)) for u in range(nu + 1)]
            elif key[1] == other[1]:  # same face: spoke u = 0
                pairs = [((0, v), (0, v)) for v in range(nv + 1)]
            for (ua, va), (ub, vb) in pairs:
                si, sj = gi[ua][va], gj[ub][vb]
                qa, qb = ua * (nv + 1) + va, ub * (nv + 1) + vb
                if si[0] == "fx" and sj[0] != "fx":
                    Amat[pj, qb] = 0.0
                    bvec[pj, qb] = si[1]
                elif sj[0] == "fx" and si[0] != "fx":
                    Amat[pi, qa] = 0.0
                    bvec[pi, qa] = sj[1]
