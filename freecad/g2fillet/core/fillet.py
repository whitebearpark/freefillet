"""Curvature-continuous fillet (G1/G2/G3) on solid edges.

Strategy (see DECISIONS.md, D-002): OCCT's rolling-ball fillet is used as a *scaffold*.
It supplies the contact lines (identical to an equivalent-radius G2 fillet, which stops at
the same lines) and the trimmed neighbour faces. We then replace each fillet face with our
own blend surface built from planar G<k> cross-sections, re-trim the end faces with the
new end sections, sew, and validate. Anything that fails returns the original shape and a
message; nothing broken is ever returned.
"""
import math
from dataclasses import dataclass, field

import FreeCAD as App
import Part

from .section import unit
from .blend import face_end_data, section_poles, build_blend_surface

V = App.Vector


class FilletError(Exception):
    """Clean, user-facing failure. The caller keeps the original shape."""


class NotSupportedYet(FilletError):
    """A configuration planned for a later phase (chains, corners, ...)."""


@dataclass
class FilletResult:
    shape: object
    ok: bool
    messages: list = field(default_factory=list)
    reports: list = field(default_factory=list)   # (label, SeamReport)
    fillet_faces: list = field(default_factory=list)


# ---------------------------------------------------------------- helpers

def _face_mid(face):
    u0, u1, v0, v1 = face.ParameterRange
    return face.valueAt(0.5 * (u0 + u1), 0.5 * (v0 + v1))


def _points_on_face(face, count=5):
    """A few points guaranteed to lie on the face (triangle centroids snapped to the surface)."""
    pts, tris = face.tessellate(max(face.BoundBox.DiagonalLength / 20.0, 1e-3))
    out = []
    step = max(1, len(tris) // count)
    for tri in tris[::step][:count]:
        c = (pts[tri[0]] + pts[tri[1]] + pts[tri[2]]) * (1.0 / 3.0)
        u, v = face.Surface.parameter(c)
        out.append(face.Surface.value(u, v))
    return out or [_face_mid(face)]


def _is_new_face(face, skin, tol):
    return all(skin.distToShape(Part.Vertex(p))[0] > tol for p in _points_on_face(face))


def _normal_at_point(face, p):
    u, v = face.Surface.parameter(p)
    return unit(face.normalAt(u, v))


def _neighbours(shape, face, edge):
    return [f for f in shape.ancestorsOfType(edge, Part.Face) if not f.isSame(face)]


def _is_seam(face, edge):
    """True for a seam edge (in the loop twice). Face.Edges lists it once; OrderedEdges twice."""
    return any(sum(1 for e in w.OrderedEdges if e.isSame(edge)) > 1 for w in face.Wires)


def dihedral_interior_angle(shape, edge, t):
    """Angle (rad) of the wedge the rolling ball sits in, at edge parameter t."""
    faces = shape.ancestorsOfType(edge, Part.Face)
    if len(faces) != 2:
        raise FilletError("edge is not shared by exactly two faces")
    p = edge.valueAt(t)
    na = _normal_at_point(faces[0], p)
    nb = _normal_at_point(faces[1], p)
    return math.pi - math.acos(max(-1.0, min(1.0, na.dot(nb))))


def chord_to_radius(shape, edge, chord, samples=9):
    """First estimate of the rolling-ball radius for a chord: chord = 2 R cos(alpha / 2).

    Exact for flat faces meeting at a constant angle alpha; mean over the edge otherwise.
    """
    t0, t1 = edge.ParameterRange
    alphas = [dihedral_interior_angle(shape, edge, t0 + (t1 - t0) * (i + 0.5) / samples) for i in range(samples)]
    radii = [chord / (2.0 * math.cos(a / 2.0)) for a in alphas]
    return sum(radii) / len(radii)


CHORD_REL_TOL = 2e-3  # largest allowed chord variation along the edge with one radius


def measured_chords(shape, edge, radius, samples=15):
    """Chord between OCCT's contact lines, in planes normal to the edge, at sample stations."""
    try:
        scaffold = shape.makeFillet(radius, [edge])
    except Part.OCCError as exc:
        raise FilletError(f"the fillet does not fit here (scaffold failed: {exc})")
    skin = Part.Compound(shape.Faces)
    ffaces = [f for f in scaffold.Faces if _is_new_face(f, skin, 1e-5 * radius)]
    chords = []
    for sg in _segments(shape, edge, scaffold, ffaces, 2, 0.5, radius):
        eA, eB = sg.eA, sg.eB
        t0, t1 = eA.ParameterRange
        r = None
        for i in range(samples):
            t = t0 + (t1 - t0) * (0.02 + 0.96 * i / (samples - 1))
            PA = eA.valueAt(t)
            N = sg.T_at(PA)
            try:
                r = _solve_on_curve_in_plane(eB, PA, N, eB.Curve.parameter(PA) if r is None else r)
            except FilletError:
                r = None  # this plane misses the other contact line near an end; skip it
                continue
            chords.append((eB.valueAt(r) - PA).Length)
    if len(chords) < 0.6 * samples * len(ffaces):
        raise FilletError("could not measure the chord along this edge")
    return chords


def chord_radius(shape, edge, chord, rel_tol=CHORD_REL_TOL):
    """Radius whose OCCT contact lines are `chord` apart (secant solve on the measured mean).

    Refuses cleanly when one radius cannot hold the chord constant along the edge (varying
    face angle or curvature); that case needs the add-on's own contact solver (planned).
    """
    r0 = chord_to_radius(shape, edge, chord)
    cs0 = measured_chords(shape, edge, r0)
    c0 = sum(cs0) / len(cs0)
    r1 = r0 * chord / c0
    for _ in range(8):
        cs = measured_chords(shape, edge, r1)
        c1 = sum(cs) / len(cs)
        if abs(c1 - chord) < 1e-7 * chord:
            break
        r0, c0, r1 = r1, c1, r1 + (chord - c1) * (r1 - r0) / (c1 - c0) if abs(c1 - c0) > 1e-15 else r1
    if max(abs(c - chord) for c in cs) > rel_tol * chord:
        raise NotSupportedYet(
            f"chord-length mode: one radius cannot hold a constant {chord:g} mm chord on this edge "
            f"(it varies {min(cs):.3f}-{max(cs):.3f} mm); this needs the add-on's own contact "
            "solver (planned). Use equivalent-radius mode for this edge for now.")
    return r1


def _solve_on_curve_in_plane(edge, P0, N, guess):
    """Parameter r of `edge` with (edge(r) - P0) . N = 0, Newton from `guess`."""
    r = guess
    t0, t1 = edge.ParameterRange
    closed = edge.isClosed()
    for _ in range(50):
        f = (edge.valueAt(r) - P0).dot(N)
        df = edge.derivative1At(r).dot(N)
        if abs(df) < 1e-14:
            break
        step = f / df
        r -= step
        if not closed:
            r = min(max(r, t0), t1)
        if abs(step) < 1e-13 * max(1.0, abs(t1 - t0)):
            break
    if abs((edge.valueAt(r) - P0).dot(N)) > 1e-7:
        raise FilletError("could not pair contact points across the fillet")
    return r


# ---------------------------------------------------------------- core

TANGENT_DEG = 1.0  # faces (or chain edges) meeting within this angle count as tangent


def _tangent_at_vertex(edge, vertex):
    """Unit tangent of `edge` at `vertex`, pointing away from the vertex into the edge."""
    t0, t1 = edge.ParameterRange
    at_start = (edge.valueAt(t0) - vertex.Point).Length <= (edge.valueAt(t1) - vertex.Point).Length
    d = unit(edge.derivative1At(t0 if at_start else t1))
    return d if at_start else -d


def tangent_chain(shape, edge, ang_deg=TANGENT_DEG):
    """Edges of `shape` joined to `edge` end to end with no corner (the chain OCCT fillets as one)."""
    chain = [edge]
    if edge.isClosed():
        return chain
    cos_tol = math.cos(math.radians(ang_deg))
    todo = [(edge, v) for v in edge.Vertexes]
    while todo:
        cur, v = todo.pop()
        out = -_tangent_at_vertex(cur, v)  # direction the chain continues in, beyond v
        for nxt in shape.ancestorsOfType(v, Part.Edge):
            if any(nxt.isSame(c) for c in chain) or nxt.Length < 1e-9:
                continue
            if _tangent_at_vertex(nxt, v).dot(out) > cos_tol:
                chain.append(nxt)
                todo += [(nxt, w) for w in nxt.Vertexes if not w.isSame(v)]
    return chain


def _classify_fillet_face(scaffold, fface, fillet_faces):
    """Boundary of one scaffold fillet face: 2 contact edges, cap edges (on end faces) and
    joint edges (shared with the next fillet face of the same tangent chain)."""
    contacts, caps, joints = [], [], []
    cos_tol = math.cos(math.radians(TANGENT_DEG))
    for e in fface.Edges:
        if e.Length < 1e-9 or _is_seam(fface, e):
            continue
        nbs = _neighbours(scaffold, fface, e)
        if not nbs:
            continue
        nb = nbs[0]
        mid = e.valueAt(0.5 * sum(e.ParameterRange))
        tangent = _normal_at_point(fface, mid).dot(_normal_at_point(nb, mid)) > cos_tol
        if any(nb.isSame(f) for f in fillet_faces):
            if not tangent:
                raise NotSupportedYet("fillets that meet at a corner (setback corners) arrive in Phase 4")
            joints.append((e, nb))
        else:
            (contacts if tangent else caps).append((e, nb))
    if len(contacts) != 2:
        raise NotSupportedYet(f"expected 2 contact edges on the fillet face, found {len(contacts)}")
    return contacts, caps, joints


@dataclass
class _End:
    kind: str      # "plane" (planar end face), "curved" (curved end face), "joint" (chain) or
                   # "setback" (the fillet stops short of a corner, Phase 4)
    edge: object   # the scaffold edge at this end (cap or joint)
    face: object   # end face, the neighbouring fillet face for a joint, the corner face for a setback
    normal: object = None  # section-plane normal at this end
    sb: float = None       # setback: station parameter of the setback section
    corner: object = None  # setback: the corner vertex point


def _far_vertex(edge, p):
    return max(edge.Vertexes, key=lambda v: (v.Point - p).Length).Point


class _Segment:
    """One scaffold fillet face and everything needed to build its blend surface.

    Sections are planar (D-003). The plane normal at each end is fixed by the end: the end
    face's normal for a planar end face, else the spine tangent turned to contain both contact
    points (curved end faces, chain joints; both sides of a joint get the same plane).
    """

    def __init__(self, scaffold, fface, fillet_faces, spines, k, tension, radius, in_chain,
                 corner_faces=(), corners=(), setback=None):
        self.old = fface
        self.contacts, self.caps, self.joints = _classify_fillet_face(scaffold, fface, fillet_faces)
        (self.eA, self.faceA), (self.eB, self.faceB) = self.contacts
        self.closed = self.eA.isClosed()
        self.k, self.tension, self.h = k, tension, 0.1 * radius
        probe = _points_on_face(fface, 1)[0]
        self.spine = min(spines, key=lambda e: e.distToShape(Part.Vertex(probe))[0])
        self.t0, self.t1 = self.eA.ParameterRange
        self.ends = {}
        if not self.closed:
            cands = [(e, f, False) for e, f in self.caps] + [(e, f, True) for e, f in self.joints]
            if not cands:
                raise FilletError("open fillet face with no end edges")
            for s, t in ((0.0, self.t0), (1.0, self.t1)):
                p = self.eA.valueAt(t)
                e, f, joint = min(cands, key=lambda c: c[0].distToShape(Part.Vertex(p))[0])
                kind = "joint" if joint else ("plane" if "Plane" in f.Surface.TypeId else "curved")
                if joint and any(f.isSame(c) for c in corner_faces):
                    self.ends[s] = self._setback_end(e, f, p, corners, setback, s)
                    continue
                T = self.T_at(p)
                if kind == "plane":
                    n = _normal_at_point(f, p)
                else:
                    d = unit(_far_vertex(e, p) - p)
                    n = unit(T - d * T.dot(d))
                self.ends[s] = _End(kind, e, f, n if n.dot(T) > 0 else -n)
        self.in_chain = in_chain

    def _setback_end(self, e, f, p, corners, setback, s):
        """End at a setback section: the plane normal to the spine, `setback` from the corner."""
        corner = min(corners, key=lambda c: (c - p).Length)
        sp = self.spine
        a, b = sp.ParameterRange
        if (sp.valueAt(a) - corner).Length < (sp.valueAt(b) - corner).Length:
            L = setback
        else:
            L = sp.Length - setback
        if not 0.0 < L < sp.Length or min((sp.valueAt(a) - corner).Length, (sp.valueAt(b) - corner).Length) > 1e-6:
            raise FilletError(f"the setback ({setback:g} mm) does not fit on an edge at the corner "
                              f"({sp.Length:.3g} mm long)")
        psb = sp.valueAt(sp.getParameterByLength(L))
        T = self.T_at(psb)
        t = _solve_on_curve_in_plane(self.eA, psb, T, self.eA.Curve.parameter(psb))
        sb = (t - self.t0) / (self.t1 - self.t0)
        # the setback must lie inside the scaffold face, with room for a few stations beyond it
        if not (0.02 < sb < 0.98) or (sb < 0.5) != (s == 0.0):
            raise FilletError("the setback section lies outside the fillet face (setback too short "
                              "for this corner, or the edge too short)")
        return _End("setback", e, f, T, sb=sb, corner=corner)

    def span(self):
        """Station parameter range that the final face covers (setback ends cut it short)."""
        lo = self.ends[0.0].sb if 0.0 in self.ends and self.ends[0.0].kind == "setback" else 0.0
        hi = self.ends[1.0].sb if 1.0 in self.ends and self.ends[1.0].kind == "setback" else 1.0
        return lo, hi

    def T_at(self, p):
        sp = self.spine
        if sp.isClosed():
            return unit(sp.derivative1At(sp.Curve.parameter(p)))
        return unit(sp.tangentAt(sp.Curve.parameter(p)))

    def plane_n(self, s, p):
        T = self.T_at(p)
        if self.closed or not self.ends:
            return T
        e0, e1 = self.ends[0.0], self.ends[1.0]
        lo, hi = self.span()
        s = (s - lo) / (hi - lo)  # stations past a setback extrapolate the interpolation
        if not self.in_chain:
            return unit(e0.normal * (1.0 - s) + e1.normal * s)  # D-003 single edge
        T0 = self.T_at(self.eA.valueAt(self.t0))
        T1 = self.T_at(self.eA.valueAt(self.t1))
        return unit(T + (e0.normal - T0) * (1.0 - s) + (e1.normal - T1) * s)

    def row_at(self, s, rB=None):
        """Section poles at station s in [0, 1] (A side first) and the parameter on eB."""
        t = self.t0 + (self.t1 - self.t0) * s
        PA = self.eA.valueAt(t)
        Np = self.plane_n(s, PA)
        if abs(Np.dot(unit(self.eA.tangentAt(t)))) < 0.1:
            raise FilletError("section plane nearly tangent to the contact line")
        rB = _solve_on_curve_in_plane(self.eB, PA, Np, self.eB.Curve.parameter(PA) if rB is None else rB)
        PB = self.eB.valueAt(rB)
        a = face_end_data(self.faceA, PA, Np, PB, self.h)
        b = face_end_data(self.faceB, PB, Np, PA, self.h)
        return section_poles(a, b, self.k, self.tension), rB

    def stations(self, n):
        params = [i / n for i in range(n)] if self.closed else [i / (n - 1) for i in range(n)]
        lo, hi = self.span()
        if (lo, hi) != (0.0, 1.0):
            # n stations over the face, plus up to 3 more past each setback (so the surface near
            # the setback section is interior to the interpolation, not shaped by its end)
            h = (hi - lo) / (n - 1)
            params = [lo + (hi - lo) * i / (n - 1) for i in range(n)]
            if lo > 0.0:
                params = [lo - h * j for j in range(min(3, int(lo / h)), 0, -1)] + params
            if hi < 1.0:
                params += [hi + h * j for j in range(1, min(3, int((1.0 - hi) / h)) + 1)]
        rows, rB = [], None
        for s in params:
            row, rB = self.row_at(s, rB)
            rows.append(row)
        return params, rows

    def derivative_at_end(self, s, delta=1e-3):
        """One-sided d(row)/ds at s = 0 or 1 (second-order difference inside the segment)."""
        sg = 1.0 if s == 0.0 else -1.0
        r = [self.row_at(s + sg * i * delta)[0] for i in range(3)]
        return [(r[1][j] * 4.0 - r[0][j] * 3.0 - r[2][j]) * (sg / (2.0 * delta)) for j in range(len(r[0]))]

    def extension(self, s, rows, params):
        """How far (in s) to extend past a curved end so the blend crosses the end face."""
        end = self.ends[s]
        p = self.eA.valueAt(self.t0 if s == 0.0 else self.t1)
        out = end.normal * (1.0 if s == 1.0 else -1.0)  # pointing out of the segment
        cap = end.edge
        a, b = cap.ParameterRange
        bulge = max(max((cap.valueAt(a + (b - a) * i / 20) - p).dot(out) for i in range(21)), 0.0)
        speed = min(((rows[-1][j] - rows[-2][j]).Length if s == 1.0 else (rows[1][j] - rows[0][j]).Length)
                    / (params[1] - params[0]) for j in (0, len(rows[0]) - 1))
        return 2.0 * bulge / max(speed, 1e-12) + 3.0 * (params[1] - params[0])


def _extrapolate(rows, params, s, ds):
    """Rows continued past end s by quadratic extrapolation of the last three stations."""
    h = params[1] - params[0]
    m = max(2, int(math.ceil(ds / h)))
    if s == 1.0:
        r0, r1, r2, sg = rows[-1], rows[-2], rows[-3], 1.0
    else:
        r0, r1, r2, sg = rows[0], rows[1], rows[2], -1.0
    out = []
    for j in range(1, m + 1):
        x = float(j)
        c0, c1, c2 = (x + 1) * (x + 2) / 2.0, -x * (x + 2), x * (x + 1) / 2.0
        out.append(([p0 * c0 + p1 * c1 + p2 * c2 for p0, p1, p2 in zip(r0, r1, r2)], s + sg * j * h))
    return out


def _segments(shape, edge, scaffold, fillet_faces, k, tension, radius):
    chain = tangent_chain(shape, edge)
    return [_Segment(scaffold, ff, fillet_faces, chain, k, tension, radius, len(fillet_faces) > 1)
            for ff in fillet_faces]


def _build_all(segs, n_st):
    """Blend surfaces for all segments of one chain (dicts used by assembly and checks)."""
    data = []
    for sg in segs:
        params, rows = sg.stations(n_st)
        data.append({"seg": sg, "params": params, "rows": rows, "tangents": {}})
    # chain joints: one shared section, one shared u-derivative (per unit contact length)
    joints = []  # [(scaffold joint edge, [(data, s)])]
    for d in data:
        for s, end in d["seg"].ends.items():
            if end.kind != "joint":
                continue
            rec = next((j for j in joints if j[0].isSame(end.edge)), None)
            if rec is None:
                joints.append((end.edge, [(d, s)]))
            else:
                rec[1].append((d, s))
    for _, users in joints:
        if len(users) != 2:
            raise FilletError("a chain joint is not shared by exactly two fillet faces")
        (d1, s1), (d2, s2) = users
        i1 = 0 if s1 == 0.0 else len(d1["rows"]) - 1
        i2 = 0 if s2 == 0.0 else len(d2["rows"]) - 1
        row = d1["rows"][i1]
        own = d2["rows"][i2]
        flip = (own[0] - row[0]).Length > (own[0] - row[-1]).Length
        d2["rows"][i2] = list(reversed(row)) if flip else list(row)
        # Each side keeps its own exact one-sided u-derivative. Rotation of the section plane
        # (a curved spine) only moves section points normal to the joint plane, so the two
        # cross-joint derivatives stay coplanar with the section tangent: G1 across the joint.
        # (Averaging them made the blend C1 but bent the straight side near the joint.)
        d1["tangents"][i1] = d1["seg"].derivative_at_end(s1)
        d2["tangents"][i2] = d2["seg"].derivative_at_end(s2)
    builds = []
    for d in data:
        sg, params, rows, tangents = d["seg"], d["params"], d["rows"], d["tangents"]
        for s in (0.0, 1.0):
            if s in sg.ends and sg.ends[s].kind == "curved":
                ext = _extrapolate(rows, params, s, sg.extension(s, rows, params))
                if s == 1.0:
                    rows = rows + [r for r, _ in ext]
                    params = params + [p for _, p in ext]
                else:
                    shift = len(ext)
                    rows = [r for r, _ in reversed(ext)] + rows
                    params = [p for _, p in reversed(ext)] + params
                    tangents = {i + shift: t for i, t in tangents.items()}
        surf = build_blend_surface(rows, params, periodic=sg.closed, tangents=tangents or None)
        b = {"surface": surf, "old": sg.old, "contacts": sg.contacts, "caps": sg.caps, "ends": sg.ends,
             "closed": sg.closed, "rows": rows, "seg": sg, "setbacks": {}}
        lo, hi = sg.span()
        if (lo, hi) != (0.0, 1.0):
            u0, u1, v0, v1 = surf.bounds()
            surf.segment(lo if lo > 0.0 else u0, hi if hi < 1.0 else u1, v0, v1)
            for s_end, sb in ((0.0, lo), (1.0, hi)):
                if s_end in sg.ends and sg.ends[s_end].kind == "setback":
                    tA = sg.t0 + (sg.t1 - sg.t0) * sb
                    tB = sg.row_at(sb)[1]
                    b["setbacks"][s_end] = {"sb": sb, "tA": tA, "tB": tB,
                                            "rows": _u_derivative_rows(surf, sb, 1.0 if s_end == 0.0 else -1.0,
                                                                       sg.k)}
            b["dev_contacts"] = _trimmed_contact_geometry(b)
        b["face"] = surf.toShape()
        builds.append(b)
    return builds


def _u_derivative_rows(surf, u, sign, k):
    """Section poles at u and the poles of d^m/du^m (m = 1..k) there, times sign^m.

    The blend is a tensor B-spline with one Bezier span across, so each derivative of the
    u = const section is itself a curve with poles = the derivative of each pole column. u must be
    an end of the (segmented) surface, so one-sided derivatives are taken from inside it.
    """
    poles = surf.getPoles()
    knots, mults, deg = surf.getUKnots(), surf.getUMultiplicities(), surf.UDegree
    out = [[] for _ in range(k + 1)]
    for j in range(len(poles[0])):
        c = Part.BSplineCurve()
        c.buildFromPolesMultsKnots([row[j] for row in poles], mults, knots, False, deg)
        out[0].append(c.value(u))
        for m in range(1, k + 1):
            out[m].append(c.getDN(u, m) * (sign ** m))
    return out


def _trimmed_contact_geometry(build):
    """The two contact edges cut back to the face's span (fresh edges, geometry only)."""
    sg = build["seg"]
    out = []
    for i, (e, _) in enumerate(build["contacts"]):
        out.append(Part.Edge(e.Curve, *_trimmed_range(build, i)))
    return out


def _trimmed_range(build, i):
    """Parameter range of contact edge i (0 = A, 1 = B) inside the face's span."""
    sg = build["seg"]
    e = build["contacts"][i][0]
    a, b = e.ParameterRange
    far = {0.0: None, 1.0: None}
    for s_end in (0.0, 1.0):
        info = build["setbacks"].get(s_end)
        if info is not None:
            far[s_end] = info["tA"] if i == 0 else info["tB"]
        else:
            pA = sg.eA.valueAt(sg.t0 if s_end == 0.0 else sg.t1)
            far[s_end] = (a if i == 0 and s_end == 0.0 else b if i == 0 else
                          min((a, b), key=lambda t: (e.valueAt(t) - pA).Length))
    lo, hi = sorted((far[0.0], far[1.0]))
    return lo, hi


def _cap_on_face(surf, end_face, s, tol=1e-7):
    """Edge where the (extended) blend surface crosses the curved end face, near u = s.

    For each v across the blend, Newton on u for the signed distance to the end surface. The
    cap's ends land on the contact vertices (rows at s = 0/1 start and end on the end face).
    """
    es = end_face.Surface
    u_lo, u_hi, v0, v1 = surf.bounds()

    def solve(u, v):
        for _ in range(60):
            p = surf.value(u, v)
            a, b = es.parameter(p)
            q = es.value(a, b)
            n = unit(es.normal(a, b))
            g = (p - q).dot(n)
            du = surf.getDN(u, v, 1, 0).dot(n)
            if abs(du) < 1e-14:
                raise FilletError("the fillet runs along its curved end face")
            step = g / du
            u = min(max(u - step, u_lo), u_hi)
            if abs(step) < 1e-13 and abs(g) < tol * 1e-3:
                break
        if abs(g) > tol:
            raise FilletError("the fillet does not reach across its curved end face")
        return u

    for n in (40, 80, 160):
        vs = [v0 + (v1 - v0) * i / n for i in range(n + 1)]
        us, u = [], s
        for v in vs:
            u = solve(u, v)
            us.append(u)
        if any(abs(x - u_lo) < 1e-12 or abs(x - u_hi) < 1e-12 for x in us):
            raise FilletError("the fillet's curved end face lies beyond the extended blend")
        pts = [surf.value(u, v) for u, v in zip(us, vs)]
        c = Part.BSplineCurve()
        c.interpolate(Points=pts, Parameters=vs)
        worst = 0.0
        for i in range(n):
            vm = 0.5 * (vs[i] + vs[i + 1])
            pm = c.value(vm)
            a, b = es.parameter(pm)
            worst = max(worst, (es.value(a, b) - pm).Length, surf.toShape().distToShape(Part.Vertex(pm))[0]
                        if i % 8 == 0 else 0.0)
        if worst < 1e-5:
            return Part.Edge(c)
    raise FilletError(f"could not trace the fillet's end on its curved end face ({worst:.1e} mm)")


def _rebuild_end_face(end_face, old_caps, new_caps):
    edges = [e for e in end_face.OuterWire.Edges if not any(e.isSame(c) for c in old_caps)] + new_caps
    if end_face.Wires and len(end_face.Wires) > 1:
        raise NotSupportedYet("end faces with holes are not handled yet")
    wire = Part.Wire(Part.__sortEdges__(edges))
    if not wire.isClosed():
        raise FilletError("could not close the trimmed end face")
    f = Part.Face(end_face.Surface, wire)
    f.validate()
    if f.Area < 1e-12:
        f = Part.Face(wire)
    return f


def _vertex_near(edges, p):
    return min((v for e in edges for v in e.Vertexes), key=lambda v: (v.Point - p).Length)


def _same_orientation(shape, like):
    """`shape` (same TShape, so still shared) carrying `like`'s orientation.

    A vertex taken from a reversed contact edge comes out REVERSED; swapped into the start of a
    cap edge as-is, the cap's start would be tagged as its end and the face loop broke.
    """
    if shape.Orientation != like.Orientation:
        shape.Orientation = like.Orientation
    return shape


def _ordered_from(first, others):
    """Edges in wire order, starting with `first` in its own direction, connected by shared vertices."""
    out = [first]
    cur = _vertex_near([first], first.valueAt(first.LastParameter))
    rest = list(others)
    while rest:
        nxt = next((x for x in rest if any(v.isSame(cur) for v in x.Vertexes)), None)
        if nxt is None:
            raise FilletError("blend boundary does not connect")
        rest.remove(nxt)
        out.append(nxt)
        other = [v for v in nxt.Vertexes if not v.isSame(cur)]
        cur = other[0] if other else cur
    return out


def _forward(x):
    return x.reversed() if x.Orientation == "Reversed" else x


def _oriented_like(old_edge, new_edge):
    """(old, new) pair for replaceShape with new running the same way as old."""
    o, n = _forward(old_edge), _forward(new_edge)
    m = o.valueAt(0.5 * sum(o.ParameterRange))
    to = o.Curve.tangent(o.Curve.parameter(m))[0]
    tn = n.Curve.tangent(n.Curve.parameter(m))[0]
    return (o, n if to.dot(tn) > 0 else n.reversed())


def _raise_vertex_tolerances(face):
    """Grow each vertex tolerance to cover the real gap to its edges' ends (3D and on `face`).

    Replaces ShapeFix_Edge.fixVertexTolerance, which on our iso cap edges paired a vertex with
    the far end and grew its tolerance to the cap length (mm-sized; Fusion then warped the
    fillet end after STEP export).
    """
    surf = face.Surface
    for e in face.Edges:
        a, b = e.ParameterRange
        ends = [(e.valueAt(a), e.valueAt(b))]
        try:
            c2, pa, pb = face.curveOnSurface(e)[:3]
            ends.append(tuple(surf.value(c2.value(t).x, c2.value(t).y) for t in (pa, pb)))
            # the edge tolerance must cover its own 2D/3D deviation (BOP check, other CAD)
            dev = max((surf.value(c2.value(pa + (pb - pa) * i / 200).x, c2.value(pa + (pb - pa) * i / 200).y)
                       - e.valueAt(a + (b - a) * i / 200)).Length for i in range(201))
            if 1.5 * dev > e.Tolerance:
                e.limitTolerance(1.5 * dev, 1e9)
        except Exception:  # noqa: BLE001 - no stored pcurve (planes): nothing more to cover
            pass
        for v in e.Vertexes:
            gap = max(min((v.Point - p).Length for p in pair) for pair in ends)
            need = max(gap * 1.5, e.Tolerance)  # a vertex must also cover its edge's tolerance
            if need > v.Tolerance:
                v.limitTolerance(need, 1e9)  # raises only; edits the shared vertex in place


def _bounded_face(surface, wire, pcurves=True, target_area=None):
    """Face on `surface` bounded by `wire`, keeping the wire's edges (no copies).

    Both wire orientations are tried. On a periodic or unbounded surface both give a face of
    positive area (one is the complement), so the one closest to `target_area` wins.
    """
    found = []
    for w in (wire, wire.reversed()):
        cand = Part.Face(surface, w)
        if pcurves:
            # MakeFace(surface, wire) adds no pcurves on a curved surface; add them in place so
            # edges stay shared with the neighbour faces (ShapeFix_Edge edits the edge itself).
            sfe = Part.ShapeFix.Edge()
            for x in cand.Edges:
                sfe.fixAddPCurve(x, cand, False, 1e-7)
                sfe.fixSameParameter(x)
            # on a periodic surface a projected pcurve can land one period away from its
            # neighbours (seen on a cylindrical end face); shift it back into the loop
            Part.ShapeFix.Wire(cand.OuterWire, cand, 1e-7).fixShifted()
        try:
            area = cand.Area
        except Part.OCCError:
            continue
        if area > 0 and math.isfinite(area):
            if target_area is None:
                found = [(0.0, cand)]
                break
            found.append((abs(area - target_area), cand))
    if not found:
        return None
    best = min(found, key=lambda x: x[0])[1]
    if pcurves:
        _raise_vertex_tolerances(best)
    return best


def _patch_seamed_face(face, swaps):
    """`face` with its cap edges swapped in place (faces with a seam edge, e.g. a cylinder).

    Rebuilding such a face from a wire loses the seam's second pcurve (a seam needs one at
    u = 0 and one at u = 2 pi), so the face keeps its own surface and loop; only the new caps
    get pcurves, shifted into the loop's period.
    """
    new = face.replaceShape([_oriented_like(o, n) for o, n in swaps])
    sfe = Part.ShapeFix.Edge()
    for o, n in swaps:
        x = next(e for e in new.Edges if e.isSame(n))
        sfe.fixAddPCurve(x, new, False, 1e-7)
        sfe.fixSameParameter(x)
        # no ShapeFix_Wire.fixShifted here: the other edges and the surface are shared with the
        # scaffold face, and shifting their pcurves corrupted it. Check the period instead.
        old_ends = _pcurve_ends(face, o)
        new_ends = _pcurve_ends(new, x)
        if min(max((p - q).Length for p, q in zip(old_ends, ne)) for ne in (new_ends, new_ends[::-1])) > \
                0.5 * max((old_ends[0] - old_ends[1]).Length, 1e-6) + 1e-6:
            raise FilletError("the new end edge does not land in the curved end face's period")
    _raise_vertex_tolerances(new)
    if not new.isValid() or abs(new.Area - face.Area) > 0.5 * face.Area:
        raise FilletError("could not re-trim the curved end face")
    return new


def _pcurve_ends(face, edge):
    c2, a, b = face.curveOnSurface(edge)[:3]
    return [App.Vector(c2.value(t).x, c2.value(t).y, 0) for t in (a, b)]


def _rebuild_face_with(face, swaps):
    """Copy of `face` with edges replaced per swaps [(old, new)], rebuilt from an ordered wire."""
    if len(face.Wires) > 1:
        raise NotSupportedYet("end faces with holes are not handled yet")
    if any(_is_seam(face, e) for e in face.Edges):
        return _patch_seamed_face(face, swaps)
    else:
        edges = [e for e in face.OuterWire.Edges if not any(e.isSame(o) for o, _ in swaps)]
        edges += [n for _, n in swaps]
        first = next(e for e in edges if any(e.isSame(n) for _, n in swaps))
        rest = [e for e in edges if not e.isSame(first)]
        wire = Part.Wire(_ordered_from(first, rest))
    new = _bounded_face(face.Surface, wire, pcurves="Plane" not in face.Surface.TypeId, target_area=face.Area)
    if new is None:
        raise FilletError("could not rebuild a trimmed end face")
    p = _points_on_face(face, 1)[0]
    try:
        if _normal_at_point(new, p).dot(_normal_at_point(face, p)) < 0:
            new.reverse()
    except Exception:
        pass
    return new


def _assemble_shared(scaffold, builds):
    """Swap in the new faces so they share the scaffold's exact contact edges and vertices.

    No sewing: faces share edges by identity, so nothing depends on a sewing tolerance.
    Used for open (non-closed) blends.
    """
    replacements = []
    end_new = []  # [end face, [(old cap, new cap)]]
    joint_new = []  # [(scaffold joint edge, new shared edge)]
    for b in builds:
        surf = b["surface"]
        (eA, _), (eB, _) = b["contacts"]
        new_caps = []
        for s, end in b["ends"].items():
            if end.kind == "joint":
                done = next((n for o, n in joint_new if o.isSame(end.edge)), None)
                if done is not None:  # the neighbour segment already built this section edge
                    new_caps.append(done)
                    continue
            cap = _cap_on_face(surf, end.face, s) if end.kind == "curved" else Part.Edge(surf.uIso(s))
            cap = cap.replaceShape([(v, _same_orientation(_vertex_near([eA, eB], v.Point), v))
                                    for v in cap.Vertexes])
            new_caps.append(cap)
            if end.kind == "joint":
                joint_new.append((end.edge, cap))
            else:
                rec = next((r for r in end_new if r[0].isSame(end.face)), None)
                if rec is None:
                    end_new.append([end.face, [(end.edge, cap)]])
                else:
                    rec[1].append((end.edge, cap))
        wire = Part.Wire(_ordered_from(eA, [eB] + new_caps))
        face = _bounded_face(surf, wire, target_area=b["old"].Area)
        if face is None:
            raise FilletError("could not bound the blend surface by its contact edges")
        p = _points_on_face(b["old"], 1)[0]
        if _normal_at_point(face, p).dot(_normal_at_point(b["old"], p)) < 0:
            face.reverse()
        b["face"] = face
        replacements.append((b["old"], face))
    for end_face, caps in end_new:
        replacements.append((end_face, _rebuild_face_with(end_face, caps)))
    out = scaffold.replaceShape(replacements)
    shells = out.Shells
    if len(shells) != 1 or not shells[0].isClosed():
        raise FilletError("replacing the fillet faces did not give a closed shell")
    solid = Part.Solid(shells[0])
    if solid.Volume < 0:
        solid = Part.Solid(shells[0].reversed())
    return solid


def _assemble(scaffold, builds, sew_tol):
    shared_err = None
    if all(not b["closed"] for b in builds):
        try:
            solid = _assemble_shared(scaffold, builds)
            from ..analysis.integrity import export_problems
            problems = export_problems(solid)
            if solid.isValid() and not problems:
                return solid
            shared_err = "; ".join(problems) or "shared-edge result invalid"
        except (FilletError, Part.OCCError) as exc:
            shared_err = str(exc)
        if any(e.kind != "plane" for b in builds for e in b["ends"].values()):
            raise FilletError(f"could not assemble the fillet: {shared_err}")
        for b in builds:
            b["face"] = b["surface"].toShape()
    try:
        return _assemble_sewn(scaffold, builds, sew_tol)
    except FilletError as exc:
        raise FilletError(f"{exc}" + (f" (shared-edge attempt: {shared_err})" if shared_err else ""))


def _assemble_sewn(scaffold, builds, sew_tol):
    old_fillets = [b["old"] for b in builds]
    end_map = {}  # end face hash -> (face, [old caps], [new caps])
    for b in builds:
        surf = b["surface"]
        if b["closed"]:
            continue
        for cap_edge, end_face in b["caps"]:
            # which end of the blend does this cap sit at?
            mid = cap_edge.valueAt(0.5 * sum(cap_edge.ParameterRange))
            c0 = Part.Edge(surf.uIso(0.0))
            c1 = Part.Edge(surf.uIso(1.0))
            newc = c0 if c0.distToShape(Part.Vertex(mid))[0] < c1.distToShape(Part.Vertex(mid))[0] else c1
            key = end_face.hashCode()
            rec = end_map.setdefault(key, (end_face, [], []))
            rec[1].append(cap_edge)
            rec[2].append(newc)
    keep = [f for f in scaffold.Faces
            if not any(f.isSame(o) for o in old_fillets) and f.hashCode() not in end_map]
    new_faces = [b["face"] for b in builds]
    for end_face, oc, nc in end_map.values():
        new_faces.append(_rebuild_end_face(end_face, oc, nc))
    comp = Part.Compound(keep + new_faces)
    sewn = comp.copy()
    sewn.sewShape(sew_tol)
    shells = sewn.Shells
    if len(shells) != 1:
        raise FilletError(f"sewing produced {len(shells)} shells")
    shell = shells[0]
    if not shell.isClosed():
        raise FilletError("sewn shell is not closed")
    solid = Part.Solid(shell)
    if solid.Volume < 0:
        solid = Part.Solid(shell.reversed())
    solid.fix(sew_tol, sew_tol, sew_tol)
    for f in solid.Faces:
        _raise_vertex_tolerances(f)  # tolerances that cover the real 2D/3D deviation
    return solid


def _find_face_like(shape, ref_face):
    p = _face_mid(ref_face)
    best = min(shape.Faces, key=lambda f: f.distToShape(Part.Vertex(p))[0] + (0 if "BSpline" in f.Surface.TypeId else 1))
    return best


JOINT = "chain joint"


def required_level(label, k):
    """Level a seam must reach: k on contact seams; G1 across chain joints, where the faces
    being filleted (e.g. a flat side running into a rounded corner) are themselves only G1.
    Spokes inside a setback corner (between its own patches) are held to G1 by a stiff penalty
    and measure ~0.01 deg; their curvature continuity is approximate (D-016)."""
    return min(k, 1) if label.startswith(JOINT) or label.startswith("corner spoke") else k


def _check(result_shape, builds, radius, k, tolerances=None):
    from ..analysis.continuity import seam_report
    reports, ffaces = [], []
    for b in builds:
        ffaces.append(_find_face_like(result_shape, b["face"]))
    seen = []
    n_contact = n_joint = 0
    for ff in ffaces:
        for e in ff.Edges:
            if e.Length < 1e-9 or _is_seam(ff, e) or any(e.isSame(x) for x in seen):
                continue
            nbs = _neighbours(result_shape, ff, e)
            if not nbs:
                continue
            nb = nbs[0]
            mid = e.valueAt(0.5 * sum(e.ParameterRange))
            if _normal_at_point(ff, mid).dot(_normal_at_point(nb, mid)) < math.cos(math.radians(5.0)):
                continue  # cap edge (sharp by design)
            seen.append(e)
            rep = seam_report(nb, ff, e, ref_radius=radius, tolerances=tolerances)
            if any(nb.isSame(f) for f in ffaces):
                n_joint += 1
                reports.append((f"{JOINT} {n_joint}", rep))
            else:
                n_contact += 1
                reports.append((f"contact seam {n_contact}", rep))
    return reports, ffaces


def g2_fillet(shape, edges, size, continuity=2, tension=0.5, mode="radius",
              stations=(24, 48, 96, 192), check=True, sew_tol=1e-6, tolerances=None, setback=None):
    """Fillet `edges` of solid `shape`.

    size: equivalent rolling-ball radius (mode='radius') or chord between contact lines
          (mode='chord').
    continuity: 1, 2 or 3 (G1/G2/G3).
    tension: 0..1 cross-section fullness.
    setback: distance from a corner vertex to where each edge fillet stops, where selected
             edges meet at a vertex (default 2 x radius, as Fusion 360). Phase 4, D-016.
    Returns FilletResult; on any failure result.shape is the original shape and ok is False.
    """
    msgs = []
    try:
        if continuity not in (1, 2, 3):
            raise FilletError("continuity must be 1, 2 or 3")
        if not edges:
            raise FilletError("no edges selected")
        if not shape.isValid() or not shape.Solids:
            raise FilletError("input must be a valid solid")
        current = shape
        reports, ffaces = [], []
        # Edges are processed one tangent chain at a time (OCCT fillets the whole chain);
        # later edges are found again by geometry. A selected edge in an already selected
        # chain adds nothing.
        targets, chains = [], []
        for e in edges:
            if any(any(e.isSame(c) for c in ch) for ch in chains):
                continue
            chains.append(tangent_chain(shape, e))
            targets.append((e.valueAt(0.5 * sum(e.ParameterRange)), e.Length))
        # chains that end at a common vertex are filleted together with a setback corner there
        from .setback import corner_vertices, check_corner, fillet_corner_group
        corners = corner_vertices(shape, chains)
        groups = [[ci] for ci in range(len(chains))]
        for v, cis in corners:
            check_corner(shape, v, len(cis))
            merged = [g for g in groups if any(ci in g for ci in cis)]
            groups = [g for g in groups if g not in merged] + [sorted(set(sum(merged, [])))]

        def find(mid, length):
            edge = min(current.Edges, key=lambda e: e.distToShape(Part.Vertex(mid))[0] + abs(e.Length - length))
            if edge.distToShape(Part.Vertex(mid))[0] > 1e-6:
                raise FilletError("a selected edge was consumed by an earlier fillet")
            return edge

        for group in groups:
            if len(group) > 1:
                if mode != "radius":
                    raise NotSupportedYet("chord-length mode with setback corners is not handled yet")
                gedges = [find(*targets[ci]) for ci in group]
                gcorners = []
                for v, cis in corners:
                    if set(cis) <= set(group):
                        gcorners.append(min(current.Vertexes, key=lambda w: (w.Point - v.Point).Length))
                current, reps, ff = fillet_corner_group(current, gedges, gcorners, size, continuity, tension,
                                                        stations, check, tolerances, msgs, setback)
            else:
                edge = find(*targets[group[0]])
                radius = size if mode == "radius" else chord_radius(current, edge, size)
                current, reps, ff = _fillet_one_edge(current, edge, radius, continuity, tension, stations,
                                                     check, sew_tol, tolerances, msgs)
            reports += reps
            ffaces += ff
        return FilletResult(current, True, msgs, reports, ffaces)
    except FilletError as exc:
        msgs.append(str(exc))
        return FilletResult(shape, False, msgs)
    except Part.OCCError as exc:
        msgs.append(f"OpenCASCADE error: {exc}")
        return FilletResult(shape, False, msgs)


def _fillet_one_edge(shape, edge, radius, k, tension, stations, check, sew_tol, tolerances, msgs):
    try:
        scaffold = shape.makeFillet(radius, [edge])
    except Part.OCCError as exc:
        raise FilletError(f"the fillet does not fit here (scaffold failed: {exc})")
    if not scaffold.isValid():
        raise FilletError("the fillet does not fit here (scaffold invalid)")
    scale = max(radius, 1e-6)
    skin = Part.Compound(shape.Faces)  # distance to a solid is 0 inside it; use its boundary
    fillet_faces = [f for f in scaffold.Faces if _is_new_face(f, skin, 1e-5 * scale)]
    if not fillet_faces:
        raise FilletError("no fillet face produced")
    if k == 1 and abs(tension - 0.5) < 1e-9:
        # Default G1 is the exact rolling-ball (circular) fillet, as in Fusion's "tangent"
        # fillet: OCCT's scaffold already is that. Other tensions use our cubic sections.
        solid = Part.Solid(scaffold.Shells[0]) if not scaffold.Solids else scaffold.Solids[0]
        from ..analysis.integrity import export_problems
        problems = export_problems(solid)
        if problems:  # OCCT can return "valid" fillets with mm-sized tolerances (D-009)
            raise FilletError("the fillet does not fit here (OCCT's rolling-ball fillet is not "
                              "export-clean: " + "; ".join(problems) + ")")
        if not check:
            return solid, [], []
        reports, ffaces = _check(solid, [{"face": f} for f in fillet_faces], radius, k, tolerances)
        msgs.append("G1 at default tension: exact rolling-ball fillet")
        return solid, reports, ffaces
    last_err = None
    best = None
    segs = _segments(shape, edge, scaffold, fillet_faces, k, tension, radius)
    for n_st in stations:
        builds = _build_all(segs, n_st)
        dev = max(_contact_deviation(b) for b in builds)
        if dev > MAX_CONTACT_DEV and n_st != stations[-1]:
            last_err = FilletError(f"blend misses its contact lines by {dev:.2e} mm")
            continue
        tol = max(sew_tol, 2.0 * dev)
        try:
            solid = _assemble(scaffold, builds, tol)
        except FilletError as exc:
            last_err = exc
            continue
        if not solid.isValid():
            last_err = FilletError("result solid is not valid")
            continue
        if not check:
            return solid, [], []
        reports, ffaces = _check(solid, builds, radius, k, tolerances)
        if all(r.level() >= required_level(lab, k) for lab, r in reports):
            msgs.append(f"edge done with {n_st} stations, contact deviation {dev:.1e} mm")
            return solid, reports, ffaces
        last_err = FilletError("continuity check failed: " + "; ".join(r.summary() for _, r in reports))
        best = (solid, reports, ffaces)
    if best is not None:
        msgs.append("WARNING " + str(last_err))
        return best
    raise last_err


MAX_CONTACT_DEV = 1e-4  # mm; well inside the 1e-3 mm G0 tolerance


def _contact_deviation(build, samples=60):
    worst = 0.0
    face = build["face"]
    for e in build.get("dev_contacts") or [c for c, _ in build["contacts"]]:
        t0, t1 = e.ParameterRange
        for i in range(samples):
            p = e.valueAt(t0 + (t1 - t0) * (i + 0.5) / samples)
            worst = max(worst, face.distToShape(Part.Vertex(p))[0])
    return worst
