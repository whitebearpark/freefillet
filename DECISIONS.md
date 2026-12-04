# Decisions

What was tried, what was chosen, and why. Newest last.

## D-001 Python add-on, no OCCT fork (from the brief)
A layered add-on on FreeCAD's Part API. Forking OCCT means maintaining its C++; a separate OCCT
binding (OCP/pythonocc) must match FreeCAD's OCCT build exactly to exchange shapes.

## D-002 OCCT's rolling-ball fillet as a scaffold, our surface swapped in
OCCT's G1 fillet already computes the two contact lines (marching on the faces, the part most
likely to break) and trims and joins the neighbour faces. An "equivalent radius" G2 fillet
stops at exactly the same contact lines (user confirmed against Fusion: G1 and G2 fillets of
the same radius end at the same lines). So we keep OCCT's topology and replace only the
fillet face's geometry, plus the end edges.

- Pro: phases 2–3 shrink; tangent chains come from OCCT's own propagation.
- Con: if OCCT's fillet fails, ours fails (cleanly). Setback corners and chord mode on edges
  with varying angle need our own contact solver and trimming anyway (Phase 4 and later).
- Exit plan: everything below the scaffold (`core/blend.py`, `core/section.py`, the
  continuity report) is independent of where the contact lines come from. If the corpus
  shows OCCT's scaffold failing where our own solver would not, the scaffold is swapped out
  behind `_fillet_one_edge` without touching the blend math.

## D-003 Planar cross-sections, plane family pinned to the end faces
Each cross-section is a single Bezier curve (degree 2k+1 for G<k>) lying in one plane. At the
ends of an open fillet the plane is the planar end face itself, so the new end edge lies
exactly on the end face and the end face is re-trimmed with no surface intersection. In
between, the plane normal is interpolated between the two end-face normals. For closed loops
the plane is normal to the original edge.

Why this is still exact: G2 across a seam needs G1 plus matching normal curvature in *one*
transverse direction (linkage-curve theorem). The section direction does not need to be
perpendicular to the seam. Matching the face's planar section to 2nd/3rd order in that plane
gives G2/G3. The continuity report measures in a different plane (perpendicular to the seam),
so it is an independent check, not a restatement of the construction.

## D-004 No sewing for open fillets: share edges by identity
Sewing failed on the freeform cases (an open shell, even at 1e-3 mm tolerance). Instead:
- the new face is bounded by the scaffold's *own* contact-edge objects and the new end edges
  (whose vertices are swapped for the scaffold's vertices);
- `Part.Face(surface, wire)` adds no pcurves on a curved surface, so `Part.ShapeFix.Edge`
  adds them in place (`fixAddPCurve`, `fixSameParameter`, `fixVertexTolerance`). This
  modifies the shared edge itself, so the neighbour faces keep sharing it;
- end faces are rebuilt from an ordered wire (patching them with `replaceShape` gave
  "Unorientable shape");
- `Part.__sortEdges__` copies edges, so wires are ordered by our own shared-vertex walk.
Closed loops still go through sewing (it works for them); both paths are tested.

## D-005 Station count and contact deviation
The blend's boundary rows interpolate the contact lines at stations, so between stations the
surface drifts slightly from the contact edge (3e-4 mm at 24 stations on freeform, ~4e-6 mm at
96). Stations double from 24 up to 192 until the drift is under 1e-4 mm (10% of the 1e-3 mm
G0 tolerance). Analytic cases pass at 24.

## D-006 Chord-length mode via measured chord
`chord = 2R cos(alpha/2)` is exact only for flat faces. The radius is solved by secant
iteration on the chord measured on OCCT's contact lines (in planes normal to the edge). If
one radius cannot hold the chord within 0.2% along the whole edge, it refuses with a clear
message; that case needs the planned contact solver (variable radius).

## D-007 Tension mapping
The k+1 control points at each end sit at fractions i/k of tau x (distance to the tangent
lines' near-intersection), tau = 0.2 + 0.8 x tension. Default tension 0.5 gives tau = 0.6, close
to a circle's 0.55 for G1. Curvature offsets come from the face's section curvature (G2) and
its rate (G3). Fairness test: no curvature sign change for any tension 0..1 at G1/G2/G3.
To be tuned visually against Fusion's "weight".

## D-008 Built-in zebra (reflection lines) and combs
The Curves workbench is optional. A Coin sphere map (`SoTextureCoordinateEnvironment`)
striped flat faces, so it was rejected. Instead, the texture coordinate per vertex is the
reflected view ray projected on a light axis: true reflection lines, one colour on flat
faces. It is computed for the current camera; re-run after rotating.

## D-009 Export integrity is part of "done"
A user-visible bug: in Fusion the wedge/box fillets looked tapered and changed on zoom.
FreeCAD showed nothing wrong. Cause: when the cap edge was built, the scaffold vertex swapped
in kept the orientation it had in a reversed contact edge, so the cap's start vertex was
tagged as its end. `ShapeFix_Edge.fixVertexTolerance` then "fixed" this by growing that
vertex's tolerance to the cap length (4-8 mm). FreeCAD's checker accepted it; Fusion honours
tolerances and bent the fillet end to fit.
Fixes: the swapped vertex takes the orientation of the vertex it replaces, and vertex
tolerances come from the measured gaps (`_raise_vertex_tolerances`), not ShapeFix. Every result
now has to pass `analysis/integrity.export_problems`: all tolerances <= 1e-3 mm and every
edge's 2D curve within 1e-3 mm of its 3D curve. Otherwise the shared-edge path is rejected.
The corpus tests and the STEP exporter both assert it.

## D-010 Section shape calibrated against Fusion 360 (stock settings)
The user filleted the same solids in Fusion (Tangent / Curvature, default weight) and sent the
STEP files back. Measured on sections through the fillets:
- contact lines identical to ours (equivalent radius confirmed again);
- Fusion's Tangent fillet is an exact circle. Our cubic section varied +-5% in curvature, so
  G1 at default tension now returns OCCT's rolling-ball face itself;
- Fusion's G2 section (a C2 cubic B-spline, 7-10 poles) matches our quintic when the end
  control spread is 0.42 x chord (0.424 on a 90 deg box edge, 0.414 on the shallow cone/plate
  turn). Spreading by the tangent-corner distance (D-007) matched on the box but gave a
  curvature hump near the cone contact (the bright band the user saw). Spread is now
  CHORD_SPREAD x chord, scaled by tension, capped at 0.98 x the corner distance.
  Section-curvature RMS difference vs Fusion on the cone: 0.137 -> 0.024 (1/mm).
- Superseded by D-011 (fair sections) after the wedge_60 and box_concave v2 comparison.

## D-011 Fair G2/G3 sections (two free middle control points)
v2 comparison (wedge_60, box_concave): Fusion's G2 curvature builds up more slowly at the
contact lines (0.17 vs our 0.27 1/mm at 5% across the 60 deg wedge), and our septic G3 started
flat but overshot to a higher peak, so it did not look smoother than G2. Both come from the
single Bezier having no free poles once the k+1 poles at each end are fixed.
Now: G2 is degree 7 and G3 degree 9, with 2 free middle poles that minimise the integral of
|r^(k+2)|^2 (a linear solve; the end poles are unchanged, so G2/G3 at the seams is exact).
- G2 spread 0.31 x chord (fits 0.320 on the 60 deg wedge, 0.304 on the 90 deg box). RMS vs Fusion
  G2 section curvature: box convex 0.007, box concave 0.022, wedge 60 0.027, freeform top
  0.012, cone 0.046 (1/mm; v1 cone was 0.137).
- G3 spread by turn angle: a fit of the peak-minimising spread (`g3_corner_spread`). G3 builds
  up 2-4x more gently than G2, with a peak 0.7-1.1x G2's.
- A fair section inflects once the spread passes ~0.75 (G2) / ~0.80 (G3) of the corner distance,
  at every angle 30-150 deg; spreads are capped at 0.70 / 0.75. Tested over turns 20-160 deg and
  tension 0-1.
- Along-edge check: sections are identical at 20/50/80% of the wedge (no taper); the tapering
  highlight seen in Fusion was a reflection of the neighbouring body.
