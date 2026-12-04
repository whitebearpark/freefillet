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
    return sum(1 for e in face.Edges if e.isSame(edge)) > 1 or (
        hasattr(face, "isSeam") and face.isSeam(edge))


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
    for ff in ffaces:
        contacts, _ = _classify_fillet_face(scaffold, ff, ffaces)
        (eA, _), (eB, _) = contacts
        t0, t1 = eA.ParameterRange
        r = None
        for i in range(samples):
            t = t0 + (t1 - t0) * (0.02 + 0.96 * i / (samples - 1))
            PA = eA.valueAt(t)
            N = unit(edge.tangentAt(edge.Curve.parameter(PA)))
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

def _classify_fillet_face(scaffold, fface, fillet_faces):
    contacts, caps = [], []
    for e in fface.Edges:
        if e.Length < 1e-9 or _is_seam(fface, e):
            continue
        nbs = _neighbours(scaffold, fface, e)
        if not nbs:
            continue
        nb = nbs[0]
        if any(nb.isSame(f) for f in fillet_faces):
            raise NotSupportedYet("fillets that meet other fillets (edge chains, corners) arrive in Phases 3-4")
        mid = e.valueAt(0.5 * sum(e.ParameterRange))
        tangent = _normal_at_point(fface, mid).dot(_normal_at_point(nb, mid)) > math.cos(math.radians(1.0))
        (contacts if tangent else caps).append((e, nb))
    if len(contacts) != 2:
        raise NotSupportedYet(f"expected 2 contact edges on the fillet face, found {len(contacts)}")
    return contacts, caps


def _section_plane_normals(eA, caps, T_orig_at, closed):
    """Returns a function s -> unit section-plane normal along contact edge eA (s in [0, 1])."""
    if closed or not caps:
        return lambda s, p: T_orig_at(p)
    t0, t1 = eA.ParameterRange
    ends = []
    for s, t in ((0.0, t0), (1.0, t1)):
        p = eA.valueAt(t)
        cap = min(caps, key=lambda c: c[0].distToShape(Part.Vertex(p))[0])
        end_face = cap[1]
        if "Plane" not in end_face.Surface.TypeId:
            raise NotSupportedYet("fillet ending on a curved end face needs surface trimming (planned)")
        n = _normal_at_point(end_face, p)
        if n.dot(T_orig_at(p)) < 0:
            n = -n
        ends.append(n)
    n0, n1 = ends
    return lambda s, p: unit(n0 * (1.0 - s) + n1 * s)


def _build_one(original, orig_edge, scaffold, fface, fillet_faces, k, tension, stations, radius):
    contacts, caps = _classify_fillet_face(scaffold, fface, fillet_faces)
    (eA, faceA), (eB, faceB) = contacts
    closed = eA.isClosed()
    oc = orig_edge.Curve

    def T_orig_at(p):
        return unit(orig_edge.tangentAt(orig_edge.Curve.parameter(p)) if not closed
                    else orig_edge.derivative1At(oc.parameter(p)))

    plane_n = _section_plane_normals(eA, caps, T_orig_at, closed)
    t0, t1 = eA.ParameterRange
    h = 0.1 * radius
    n_st = stations if not closed else stations
    params, rows = [], []
    rB = eB.Curve.parameter(eA.valueAt(t0))
    for i in range(n_st):
        s = i / (n_st - 1) if not closed else i / n_st
        t = t0 + (t1 - t0) * s
        PA = eA.valueAt(t)
        Np = plane_n(s, PA)
        if abs(Np.dot(unit(eA.tangentAt(t)))) < 0.1:
            raise FilletError("section plane nearly tangent to the contact line")
        rB = _solve_on_curve_in_plane(eB, PA, Np, eB.Curve.parameter(PA) if i == 0 else rB)
        PB = eB.valueAt(rB)
        a = face_end_data(faceA, PA, Np, PB, h)
        b = face_end_data(faceB, PB, Np, PA, h)
        rows.append(section_poles(a, b, k, tension))
        params.append(s)
    surf = build_blend_surface(rows, params, periodic=closed)
    new_face = surf.toShape()
    return {"face": new_face, "surface": surf, "old": fface, "contacts": contacts, "caps": caps,
            "closed": closed, "rows": rows}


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
    for e in face.Edges:
        a, b = e.ParameterRange
        ends = [(e.valueAt(a), e.valueAt(b))]
        try:
            c2, pa, pb = face.curveOnSurface(e)[:3]
            ends.append(tuple(face.Surface.value(c2.value(t).x, c2.value(t).y) for t in (pa, pb)))
        except Exception:  # noqa: BLE001 - no stored pcurve (planes): nothing more to cover
            pass
        for v in e.Vertexes:
            gap = max(min((v.Point - p).Length for p in pair) for pair in ends)
            need = max(gap * 1.5, e.Tolerance)  # a vertex must also cover its edge's tolerance
            if need > v.Tolerance:
                v.limitTolerance(need, 1e9)  # raises only; edits the shared vertex in place


def _bounded_face(surface, wire, pcurves=True):
    """Face on `surface` bounded by `wire`, keeping the wire's edges (no copies)."""
    for w in (wire, wire.reversed()):
        cand = Part.Face(surface, w)
        if pcurves:
            # MakeFace(surface, wire) adds no pcurves on a curved surface; add them in place so
            # edges stay shared with the neighbour faces (ShapeFix_Edge edits the edge itself).
            sfe = Part.ShapeFix.Edge()
            for x in cand.Edges:
                sfe.fixAddPCurve(x, cand, False, 1e-7)
                sfe.fixSameParameter(x)
        if cand.Area > 0:
            if pcurves:
                _raise_vertex_tolerances(cand)
            return cand
    return None


def _rebuild_face_with(face, swaps):
    """Copy of `face` with edges replaced per swaps [(old, new)], rebuilt from an ordered wire."""
    if len(face.Wires) > 1:
        raise NotSupportedYet("end faces with holes are not handled yet")
    edges = [e for e in face.OuterWire.Edges if not any(e.isSame(o) for o, _ in swaps)]
    edges += [n for _, n in swaps]
    first = next(e for e in edges if any(e.isSame(n) for _, n in swaps))
    rest = [e for e in edges if not e.isSame(first)]
    wire = Part.Wire(_ordered_from(first, rest))
    new = _bounded_face(face.Surface, wire, pcurves="Plane" not in face.Surface.TypeId)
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
    end_new = {}  # end face hash -> [face, [(old cap, new cap)]]
    for b in builds:
        surf = b["surface"]
        (eA, _), (eB, _) = b["contacts"]
        u0, u1, _, _ = surf.bounds()
        new_caps = []
        for cap_edge, end_face in b["caps"]:
            iso = min((Part.Edge(surf.uIso(u)) for u in (u0, u1)), key=lambda c: c.distToShape(cap_edge)[0])
            iso = iso.replaceShape([(v, _same_orientation(_vertex_near([eA, eB], v.Point), v))
                                    for v in iso.Vertexes])
            new_caps.append(iso)
            end_new.setdefault(end_face.hashCode(), [end_face, []])[1].append((cap_edge, iso))
        wire = Part.Wire(_ordered_from(eA, [eB] + new_caps))
        face = _bounded_face(surf, wire)
        if face is None:
            raise FilletError("could not bound the blend surface by its contact edges")
        p = _points_on_face(b["old"], 1)[0]
        if _normal_at_point(face, p).dot(_normal_at_point(b["old"], p)) < 0:
            face.reverse()
        b["face"] = face
        replacements.append((b["old"], face))
    for end_face, caps in end_new.values():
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
        u0, u1, _, _ = surf.bounds()
        for cap_edge, end_face in b["caps"]:
            # which end of the blend does this cap sit at?
            mid = cap_edge.valueAt(0.5 * sum(cap_edge.ParameterRange))
            c0 = Part.Edge(surf.uIso(u0))
            c1 = Part.Edge(surf.uIso(u1))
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
    return solid


def _find_face_like(shape, ref_face):
    p = _face_mid(ref_face)
    best = min(shape.Faces, key=lambda f: f.distToShape(Part.Vertex(p))[0] + (0 if "BSpline" in f.Surface.TypeId else 1))
    return best


def _check(result_shape, builds, radius, k, tolerances=None):
    from ..analysis.continuity import seam_report
    reports, ffaces = [], []
    for b in builds:
        ff = _find_face_like(result_shape, b["face"])
        ffaces.append(ff)
        for e in ff.Edges:
            if e.Length < 1e-9 or _is_seam(ff, e):
                continue
            nbs = _neighbours(result_shape, ff, e)
            if not nbs:
                continue
            nb = nbs[0]
            mid = e.valueAt(0.5 * sum(e.ParameterRange))
            if _normal_at_point(ff, mid).dot(_normal_at_point(nb, mid)) < math.cos(math.radians(5.0)):
                continue  # cap edge (sharp by design)
            reports.append((f"contact seam {len(reports) + 1}", seam_report(nb, ff, e, ref_radius=radius,
                                                                              tolerances=tolerances)))
    return reports, ffaces


def g2_fillet(shape, edges, size, continuity=2, tension=0.5, mode="radius",
              stations=(24, 48, 96, 192), check=True, sew_tol=1e-6, tolerances=None):
    """Fillet `edges` of solid `shape`.

    size: equivalent rolling-ball radius (mode='radius') or chord between contact lines
          (mode='chord').
    continuity: 1, 2 or 3 (G1/G2/G3).
    tension: 0..1 cross-section fullness.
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
        # Edges are processed one at a time; later edges are found again by geometry.
        targets = [(e.valueAt(0.5 * sum(e.ParameterRange)), e.Length) for e in edges]
        for mid, length in targets:
            edge = min(current.Edges, key=lambda e: e.distToShape(Part.Vertex(mid))[0] + abs(e.Length - length))
            if edge.distToShape(Part.Vertex(mid))[0] > 1e-6:
                raise FilletError("a selected edge was consumed by an earlier fillet")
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
        if not check:
            return solid, [], []
        reports, ffaces = _check(solid, [{"face": f} for f in fillet_faces], radius, k, tolerances)
        msgs.append("G1 at default tension: exact rolling-ball fillet")
        return solid, reports, ffaces
    last_err = None
    best = None
    for n_st in stations:
        builds = [_build_one(shape, edge, scaffold, ff, fillet_faces, k, tension, n_st, radius)
                  for ff in fillet_faces]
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
        if all(r.level() >= k for _, r in reports):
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
    for e, _ in build["contacts"]:
        t0, t1 = e.ParameterRange
        for i in range(samples):
            p = e.valueAt(t0 + (t1 - t0) * (i + 0.5) / samples)
            worst = max(worst, face.distToShape(Part.Vertex(p))[0])
    return worst
