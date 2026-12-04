"""Setback corners in a solid (Phase 4, D-016): edge fillets meeting at a vertex.

OCCT fillets all edges of the group at once (its rolling-ball corner is only a scaffold: it
gives the contact lines and the trimmed faces). Every edge fillet face that touches the corner
is rebuilt to stop at its setback section; the corner faces OCCT made are dropped; the 2n-sided
hole is filled by `corner.corner_patches`; the planar faces at the vertex get trim curves; and
the solid is assembled from faces that share edges by identity (no sewing, D-004).
"""
import math

import Part

from .corner import corner_patches, Arrival, CornerFace, CornerError, _V
from .fillet import (FilletError, NotSupportedYet, _Segment, _build_all, _cap_on_face, _bounded_face,
                     _ordered_from, _vertex_near, _same_orientation, _rebuild_face_with, _is_new_face,
                     _neighbours, _normal_at_point, _points_on_face, _is_seam, _contact_deviation,
                     _raise_vertex_tolerances, tangent_chain, TANGENT_DEG, MAX_CONTACT_DEV, JOINT)

SETBACK_FACTOR = 2.0  # default setback distance / radius (Fusion 360's default, measured: 6.0 mm at R3)
CORNER_SEAM = "corner/fillet seam"
FACE_SEAM = "corner/face seam"
SPOKE = "corner spoke"


def corner_vertices(shape, chains):
    """Vertices where two or more of the selected chains end: [(vertex, [chain indices])]."""
    ends = []
    for ci, ch in enumerate(chains):
        for e in ch:
            for v in e.Vertexes:
                # a chain end: v is on only one edge of this chain
                if sum(1 for x in ch for w in x.Vertexes if w.isSame(v)) == 1:
                    ends.append((v, ci))
    out = []
    for v, ci in ends:
        rec = next((r for r in out if r[0].isSame(v)), None)
        if rec is None:
            out.append((v, [ci]))
        elif ci not in rec[1]:
            rec[1].append(ci)
    return [(v, cs) for v, cs in out if len(cs) > 1]


def check_corner(shape, vertex, n_chains):
    """Refuse corner configurations not handled yet (clear messages)."""
    edges = [e for e in shape.ancestorsOfType(vertex, Part.Edge) if e.Length > 1e-9]
    if len(edges) != n_chains:
        raise NotSupportedYet(
            f"a setback corner needs every edge at the vertex filleted ({n_chains} of {len(edges)} "
            "edges selected); select the remaining edges too")
    faces = shape.ancestorsOfType(vertex, Part.Face)
    if any("Plane" not in f.Surface.TypeId for f in faces):
        raise NotSupportedYet("setback corners between curved faces are not handled yet (planar faces only)")


def _contact_count(scaffold, face, new_faces):
    cos_tol = math.cos(math.radians(TANGENT_DEG))
    n = 0
    for e in face.Edges:
        if e.Length < 1e-6 or _is_seam(face, e):
            continue
        nbs = _neighbours(scaffold, face, e)
        if not nbs or any(nbs[0].isSame(f) for f in new_faces):
            continue
        mid = e.valueAt(0.5 * sum(e.ParameterRange))
        if _normal_at_point(face, mid).dot(_normal_at_point(nbs[0], mid)) > cos_tol:
            n += 1
    return n


def _edge_from_poles(poles, va, vb):
    """Edge on the Bezier `poles` (array) as a one-span B-spline, ends swapped for shared vertices."""
    c = Part.BSplineCurve()
    n = len(poles) - 1
    c.buildFromPolesMultsKnots([_V(p) for p in poles], [n + 1, n + 1], [0.0, 1.0], False, n)
    return _with_vertices(Part.Edge(c), va, vb)


def _oriented(shared, like):
    return shared if shared.Orientation == like.Orientation else shared.reversed()


def _with_vertices(edge, va, vb):
    """`edge` with its end vertices replaced by the shared vertices va (start) and vb (end)."""
    subs = []
    for v in edge.Vertexes:
        tgt = va if (v.Point - va.Point).Length <= (v.Point - vb.Point).Length else vb
        if (v.Point - tgt.Point).Length > 1e-6:
            raise FilletError("corner edge does not end on its vertex")
        subs.append((v, _oriented(tgt, v)))
    return edge.replaceShape(subs)


def _patch_surface(P):
    nu, nv = P.shape[0] - 1, P.shape[1] - 1
    s = Part.BSplineSurface()
    s.buildFromPolesMultsKnots([[_V(P[u, v]) for v in range(nv + 1)] for u in range(nu + 1)],
                               [nu + 1, nu + 1], [nv + 1, nv + 1], [0.0, 1.0], [0.0, 1.0],
                               False, False, nu, nv)
    return s


def _rebuild_with(face, removed, added):
    """`face` rebuilt with edges `removed` taken out and `added` put in (outer wire only)."""
    if len(face.Wires) > 1:
        raise NotSupportedYet("faces with holes at a setback corner are not handled yet")
    keep = [e for e in face.OuterWire.Edges if not any(e.isSame(r) for r in removed)]
    edges = keep + list(added)
    wire = Part.Wire(_ordered_from(added[0], [e for e in edges if not e.isSame(added[0])]))
    if not wire.isClosed():
        raise FilletError("could not close a trimmed face at the corner")
    new = _bounded_face(face.Surface, wire, pcurves="Plane" not in face.Surface.TypeId, target_area=None)
    if new is None:
        raise FilletError("could not rebuild a face at the corner")
    p = _points_on_face(face, 1)[0]
    if _normal_at_point(new, p).dot(_normal_at_point(face, p)) < 0:
        new.reverse()
    return new


def fillet_corner_group(shape, edges, corners, radius, k, tension, stations, check, tolerances, msgs,
                        setback=None):
    """Fillet the chains through `edges` together, with setback corners at `corners` (vertices)."""
    setback = SETBACK_FACTOR * radius if setback is None else setback
    try:
        scaffold = shape.makeFillet(radius, edges)
    except Part.OCCError as exc:
        raise FilletError(f"the fillet does not fit here (scaffold failed: {exc})")
    if not scaffold.isValid():
        raise FilletError("the fillet does not fit here (scaffold invalid)")
    skin = Part.Compound(shape.Faces)
    new_faces = [f for f in scaffold.Faces if _is_new_face(f, skin, 1e-5 * radius)]
    fillet_faces = [f for f in new_faces if _contact_count(scaffold, f, new_faces) == 2]
    corner_faces = [f for f in new_faces if not any(f.isSame(g) for g in fillet_faces)]
    if not corner_faces or len(fillet_faces) + len(corner_faces) != len(new_faces):
        raise NotSupportedYet("OCCT's fillet made no corner patch here (its fillets meet directly, seen "
                              "at a mixed convex/concave corner at R3); setback corners need their own "
                              "contact solver for this case")
    chains = [tangent_chain(shape, e) for e in edges]
    spines = [e for ch in chains for e in ch]
    cpts = [v.Point for v in corners]
    segs = []
    for ff in fillet_faces:
        probe = _points_on_face(ff, 1)[0]
        spine = min(spines, key=lambda e: e.distToShape(Part.Vertex(probe))[0])
        chain = next(ch for ch in chains if any(spine.isSame(e) for e in ch))
        segs.append(_Segment(scaffold, ff, fillet_faces + corner_faces, spines, k, tension, radius,
                             len(chain) > 1, corner_faces=corner_faces, corners=cpts, setback=setback))
    if not any(e.kind == "setback" for sg in segs for e in sg.ends.values()):
        raise NotSupportedYet("no fillet face reaches OCCT's corner patch here; this corner "
                              "configuration is not handled yet")
    last_err, best = None, None
    for n_st in stations:
        builds = _build_all(segs, n_st)
        dev = max(_contact_deviation(b) for b in builds)
        if dev > MAX_CONTACT_DEV and n_st != stations[-1]:
            last_err = FilletError(f"blend misses its contact lines by {dev:.2e} mm")
            continue
        try:
            solid, patches = _assemble_corners(scaffold, builds, corner_faces, cpts, k)
        except (FilletError, CornerError, Part.OCCError) as exc:
            last_err = FilletError(f"could not assemble the setback corner: {exc}")
            continue
        from ..analysis.integrity import export_problems
        problems = export_problems(solid)
        if not solid.isValid() or problems:
            last_err = FilletError("setback corner result not clean: " + ("; ".join(problems) or "invalid solid"))
            continue
        if not check:
            return solid, [], []
        reports, ffaces = check_corner_result(solid, builds, patches, radius, tolerances)
        from .fillet import required_level
        if all(r.level() >= required_level(lab, k) for lab, r in reports):
            msgs.append(f"setback corner done with {n_st} stations, setback {setback:g} mm, "
                        f"contact deviation {dev:.1e} mm")
            return solid, reports, ffaces
        last_err = FilletError("continuity check failed: " + "; ".join(f"{lab}: {r.summary()}" for lab, r in reports
                                                                       if r.level() < required_level(lab, k)))
        best = (solid, reports, ffaces)
    if best is not None:
        msgs.append("WARNING " + str(last_err))
        return best
    raise last_err


def _assemble_corners(scaffold, builds, corner_faces, cpts, k):
    """Shell from the scaffold's untouched faces plus every rebuilt / new face (shared edges)."""
    mods = []  # [face, removed edges, added edges]

    def modify(face, removed, added):
        rec = next((m for m in mods if m[0].isSame(face)), None)
        if rec is None:
            mods.append([face, list(removed), list(added)])
        else:
            rec[1] += removed
            rec[2] += added

    # ---- corners: one solve per corner vertex
    arrivals_of = {}  # corner index -> [(build, s_end)]
    for b in builds:
        for s_end, info in b["setbacks"].items():
            ci = min(range(len(cpts)), key=lambda c: (cpts[c] - b["ends"][s_end].corner).Length)
            arrivals_of.setdefault(ci, []).append((b, s_end))
    contact_vertex = {}  # (id(build), s_end, 0|1) -> shared vertex at the setback contact
    halves = {}          # (id(build), s_end) -> [half section edges]
    patch_faces = []
    patch_meta = []      # (face, build, s_end) for orientation
    trims_on = []        # (scaffold face, [trim edges])
    for ci, arr in arrivals_of.items():
        cfaces = []

        def fidx(f):
            for i, g in enumerate(cfaces):
                if g.isSame(f):
                    return i
            cfaces.append(f)
            return len(cfaces) - 1

        arrivals = []
        for b, s_end in arr:
            sg = b["seg"]
            arrivals.append(Arrival(b["setbacks"][s_end]["rows"], fidx(sg.faceA), fidx(sg.faceB)))
        planes = [CornerFace(f.Surface.Position, f.Surface.Axis) for f in cfaces]
        res = corner_patches(arrivals, planes, k)
        nu, nv = res.nu, res.nv
        P = {(p.arrival, p.face): p.poles for p in res.patches}
        vC = Part.Vertex(res.centre)
        vM = {i: Part.Vertex(_V(P[(i, arrivals[i].face_a)][nu, 0])) for i in range(len(arrivals))}
        vF = {f: Part.Vertex(_V(P[(res.trim_ends[f][0], f)][0, nv])) for f in range(len(cfaces))}
        vV = {}
        for i, (b, s_end) in enumerate(arr):
            for side, f in ((0, arrivals[i].face_a), (1, arrivals[i].face_b)):
                vV[(i, f)] = Part.Vertex(_V(P[(i, f)][nu, nv]))
                contact_vertex[(id(b), s_end, side)] = vV[(i, f)]
        spoke_arr = {i: _edge_from_poles(P[(i, arrivals[i].face_a)][:, 0], vC, vM[i]) for i in range(len(arrivals))}
        spoke_face = {f: _edge_from_poles(P[(res.trim_ends[f][0], f)][0, :], vC, vF[f]) for f in range(len(cfaces))}
        half = {key: _edge_from_poles(P[key][nu, :], vM[key[0]], vV[key]) for key in P}
        trim = {key: _edge_from_poles(P[key][:, nv], vF[key[1]], vV[key]) for key in P}
        for i, (b, s_end) in enumerate(arr):
            halves[(id(b), s_end)] = [half[(i, arrivals[i].face_a)], half[(i, arrivals[i].face_b)]]
        for f, face in enumerate(cfaces):
            trims_on.append((face, [trim[key] for key in P if key[1] == f]))
        for key, poles in P.items():
            surf = _patch_surface(poles)
            wire = Part.Wire(_ordered_from(spoke_arr[key[0]], [half[key], trim[key], spoke_face[key[1]]]))
            face = _bounded_face(surf, wire, target_area=Part.Face(surf).Area)
            if face is None:
                raise FilletError("could not bound a corner patch")
            patch_faces.append(face)
            patch_meta.append((face, half[key]))

    # ---- edge fillet faces
    fillet_new = []
    joint_new = []
    for b in builds:
        surf = b["surface"]
        sg = b["seg"]
        contacts = []
        for side, (e, nb) in enumerate(b["contacts"]):
            if not b["setbacks"]:
                contacts.append(e)
                continue
            from .fillet import _trimmed_range
            lo, hi = _trimmed_range(b, side)
            c = Part.Edge(e.Curve, lo, hi)
            subs = []
            for v in c.Vertexes:
                sv = None
                for s_end in b["setbacks"]:
                    cv = contact_vertex[(id(b), s_end, side)]
                    if (cv.Point - v.Point).Length < 1e-6:
                        sv = cv
                if sv is None:  # far end: the scaffold's own vertex
                    sv = _vertex_near([e], v.Point)
                    if (sv.Point - v.Point).Length > 1e-6:
                        raise FilletError("trimmed contact edge does not end on a vertex")
                subs.append((v, _oriented(sv, v)))
            c = c.replaceShape(subs)
            contacts.append(c)
            modify(nb, [e], [c])
        new_caps = []
        for s_end, end in b["ends"].items():
            if end.kind == "setback":
                new_caps += halves[(id(b), s_end)]
                continue
            if end.kind == "joint":
                done = next((n for o, n in joint_new if o.isSame(end.edge)), None)
                if done is not None:
                    new_caps.append(done)
                    continue
            u0, u1, _, _ = surf.bounds()
            cap = _cap_on_face(surf, end.face, s_end) if end.kind == "curved" else \
                Part.Edge(surf.uIso(u0 if s_end == 0.0 else u1))
            cap = cap.replaceShape([(v, _same_orientation(_vertex_near(contacts, v.Point), v)) for v in cap.Vertexes])
            new_caps.append(cap)
            if end.kind == "joint":
                joint_new.append((end.edge, cap))
            else:
                modify(end.face, [end.edge], [cap])
        wire = Part.Wire(_ordered_from(contacts[0], contacts[1:] + new_caps))
        face = _bounded_face(surf, wire, target_area=Part.Face(surf).Area)
        if face is None:
            raise FilletError("could not bound the blend surface by its contact edges")
        p = _points_on_face(face, 1)[0]
        q = b["old"].Surface.value(*b["old"].Surface.parameter(p))
        if _normal_at_point(face, p).dot(_normal_at_point(b["old"], q)) < 0:
            face.reverse()
        b["face"] = face
        fillet_new.append(face)
    # corner patches face the same way as the fillet they continue
    for face, h in patch_meta:
        mid = h.valueAt(0.5 * sum(h.ParameterRange))
        ff = next(f for f in fillet_new if any(e.isSame(h) for e in f.Edges))
        if _normal_at_point(face, mid).dot(_normal_at_point(ff, mid)) < 0:
            face.reverse()
    # planar faces at the corners: drop edges shared with OCCT's corner faces, add the trims
    for face, trims in trims_on:
        gone = [e for e in face.Edges if any(e.isSame(x) for c in corner_faces for x in c.Edges)]
        modify(face, gone, trims)
    rebuilt = []
    for face, removed, added in mods:
        if any(_is_seam(face, e) for e in face.Edges):
            if len(removed) != len(added):
                raise NotSupportedYet("a seamed face at a setback corner is not handled yet")
            rebuilt.append(_rebuild_face_with(face, list(zip(removed, added))))
        else:
            rebuilt.append(_rebuild_with(face, removed, added))
    gone = [b["old"] for b in builds] + list(corner_faces) + [m[0] for m in mods]
    keep = [f for f in scaffold.Faces if not any(f.isSame(g) for g in gone)]
    shell = Part.Shell(keep + rebuilt + fillet_new + patch_faces)
    if not shell.isClosed():
        raise FilletError("the faces round the setback corner do not close")
    solid = Part.Solid(shell)
    if solid.Volume < 0:
        solid = Part.Solid(shell.reversed())
    for f in patch_faces:
        _raise_vertex_tolerances(f)
    return solid, patch_faces


def check_corner_result(solid, builds, patches, radius, tolerances=None):
    """Seam reports: contact seams, chain joints, corner/fillet, corner/face and spoke seams."""
    from ..analysis.continuity import seam_report
    from .fillet import _find_face_like
    ffaces = [_find_face_like(solid, b["face"]) for b in builds]
    pfaces = [_find_face_like(solid, p) for p in patches]
    reports, seen = [], []
    counts = {}

    def label(kind):
        counts[kind] = counts.get(kind, 0) + 1
        return f"{kind} {counts[kind]}"

    for ff in ffaces + pfaces:
        for e in ff.Edges:
            if e.Length < 1e-9 or _is_seam(ff, e) or any(e.isSame(x) for x in seen):
                continue
            nbs = _neighbours(solid, ff, e)
            if not nbs:
                continue
            nb = nbs[0]
            mid = e.valueAt(0.5 * sum(e.ParameterRange))
            if _normal_at_point(ff, mid).dot(_normal_at_point(nb, mid)) < math.cos(math.radians(5.0)):
                continue  # sharp end edge
            seen.append(e)
            is_p = any(ff.isSame(p) for p in pfaces)
            nb_p = any(nb.isSame(p) for p in pfaces)
            nb_f = any(nb.isSame(f) for f in ffaces)
            if is_p and nb_p:
                kind = SPOKE
            elif is_p or nb_p:
                kind = CORNER_SEAM if (nb_f or not is_p) else FACE_SEAM
            elif nb_f:
                kind = JOINT
            else:
                kind = "contact seam"
            # corner patches build up curvature steeply next to their seams: a 0.05 R sampling
            # window blurs that into a false G3 miss (43% at R3 G3 on the box; 0.002% at 0.01 R)
            h = 0.01 * radius if kind in (CORNER_SEAM, FACE_SEAM, SPOKE) else None
            reports.append((label(kind), seam_report(nb, ff, e, ref_radius=radius, tolerances=tolerances, h=h)))
    return reports, ffaces + pfaces
