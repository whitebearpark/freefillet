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

## D-012 Tangent edge chains: one blend per scaffold face, shared joint sections (Phase 3)
OCCT fillets a whole tangent chain from one edge and makes one fillet face per chain edge.
We keep that topology: each scaffold face gets its own blend surface, and neighbouring blends
share the joint edge by identity (built once, reused by the second face, no sewing).
- Joint section: the plane through both contact vertices nearest to normal to the spine there;
  both sides compute the same plane, and the second side reuses the first side's poles, so
  the two iso-curves are the same curve.
- Inside a chain segment the plane normal follows the spine tangent, blended to the end
  normals (end face or joint). Single edges keep D-003's interpolation unchanged.
- Across the joint each side's u-interpolation is given its *own* one-sided derivative
  (second-order difference, delta = 1e-3). Turning the section plane about the spine's
  curvature axis only moves section points normal to the joint plane, so both cross-joint
  derivatives are coplanar with the section tangent: G1 (measured 0.0000 deg).
  Tried first: one averaged derivative per unit contact length (C1). It forced the straight
  side to take part of the arc side's rotation: the stadium loop needed 192 stations (59 s
  vs 5 s) and its joint curvature jump rose to 60-100% against the rolling ball's 50%.
- Joints are required to reach G1 only. The faces being filleted (flat side into a rounded
  corner) are themselves only G1 there, and OCCT's rolling-ball fillet has the same
  curvature jump (`required_level`; tests assert ours is no larger). Straight chain segments
  stay exactly straight up to the joint (tested).
- Selecting several edges of one chain fillets the chain once.

## D-013 Fillets ending on curved end faces (Phase 3)
The end section plane cannot be the end face any more. Instead:
- the end plane is the spine tangent turned to contain both contact vertices;
- the blend is extended past that end by quadratic extrapolation of the last three section
  rows (far enough to cover twice the scaffold cap's bulge, plus 3 stations). Rows inside
  the face stay exact; only rows outside the trimmed face are extrapolated;
- the cap edge is traced as blend ∩ end surface (Newton on u for each of 41-161 v values,
  interpolated, checked to 1e-5 mm). Its ends land on the contact vertices, which are swapped in;
- the end face is rebuilt around the new cap. On a periodic surface both wire orientations
  give positive area (one is the complement), so the face nearest the old face's area wins,
  and `ShapeFix_Wire.fixShifted` moves projected pcurves back into the loop's period. An
  end face with a seam (the rib's cylinder) is patched in place instead (`replaceShape`
  plus the new cap's pcurve). Rebuilding it from a copied surface lost the seam's second
  pcurve, and running fixShifted on the patched face shifted pcurves shared with the scaffold
  face and corrupted it.
Corpus: `end_on_cylinder` (slanted, convex cylinder end), `rib_on_cylinder` (seamed end face).

## D-014 Tolerances cover the real 2D/3D deviation; strict BOP check
`Shape.check(True)` (BOPAlgo) failed on freeform_top and the closed loops before Phase 3: the
blend meets its contact edges within the D-005 budget (up to ~1e-4 mm) but the edges kept
~1e-7 tolerances. `_raise_vertex_tolerances` now also raises each edge's tolerance to 1.5x
its measured pcurve deviation (200 samples), on the shared-edge and sewn paths. Every corpus
result now passes the strict check (asserted in the tests), still far below 1e-3 mm.
Also: `_is_seam` never fired (FreeCAD has no `Face.isSeam`, and `Face.Edges` lists a seam
once). It now counts the edge in `Wire.OrderedEdges`, where a seam appears twice.
The G1 fast path (OCCT's own face) now runs `export_problems` too: on a 4 mm rib at R3,
OCCT returned a "valid" fillet with a 31 mm tolerance.

## D-015 Phase 3 accepted after Fusion review (v4)
The user compared the v4 STEP set in Fusion renders against Fusion's own fillets of the plain
copies: `chain_stadium_loop` (G1/G2/G3 vs Fusion, highlights run through the chain joints
without a visible break) and `rib_on_cylinder` (G1-G3 vs Fusion, including close-ups of the G3
contact tangency and its end on the cylinder). Verdict: looks right, no visible defects. No
section-shape constants were changed in Phase 3, so the D-010/D-011 calibration still holds.

## D-016 Setback corners (Phase 4, first part)
Measured on the user's Fusion R3 setback corner (`tests/reference/fusion`): each edge fillet
stops 2R from the vertex at a section normal to its edge; the face trim curves are circular
arcs of radius R (G1 to the contact lines); the corner is 6 bicubic patches (centre, side
midpoints). Fusion's corner is only ~G1: corner/plane seams have a curvature jump, corner/fillet
seams gaps up to 0.005 mm and kinks up to 0.6 deg, its own patch seams kinks of 0.25-0.4 deg.

Ours (`core/corner.py`, `core/setback.py`):
- Scaffold: OCCT fillets the whole group (all chains meeting at the corner) at once; its
  rolling-ball corner faces are dropped. Edge fillet faces next to a corner get a "setback"
  end: the plane normal to the spine at the setback distance (default 2R, `setback=` /
  feature property `Setback`). The blend is built with up to 3 stations past the setback (so
  the surface there is interior to the interpolation), then cut at the setback section; the
  corner reads the cut surface's one-sided u-derivatives there.
- Same layout as Fusion: one patch per (fillet, face) pair, corners C, M_fillet, V, M_face.
  Fillet side: the k+1 pole rows are the fillet continued past the setback,
  F(s_b - alpha(v)(1 - u), w), so G<k> (in fact C<k>) to the fillet by construction. alpha is
  even about the section middle (a_V at the contacts, a_M in the middle): a linear alpha left a
  kink across the middle spoke. Patch degree across: section degree + 2k (11 for G2, 15 for G3).
- Face side (planar faces only): trim curve = order-k continuation of both contact lines (the
  patch corner at V forces it) with 2 fair middle poles; the next k rows are kept in the plane.
  G<k> to the face by construction. (Fusion's G1 circular arc cannot be used for that reason.)
- Interior: one linear least-squares solve, third-order thin-plate energy, stiff penalty on the
  spoke G1 relation c_A + c_B = lam E with lam = 2 cos(pi/n)(1 - t)^3 (regular fan at the
  valence-2n centre, none at the boundary), weaker penalty on the matching G2 relation
  B_bb - A_aa - lam^2 A_tt + 2 lam A_ta = mu E + nu c_A, mu/nu refitted 4 times, faded out
  toward the centre (unfaded it made a curvature spike at the centre of the box corner).
- Calibration (box R3): trim spread 0.31 x chord (= CHORD_SPREAD_G2), a_M = 1.19 x |M - centroid of
  side midpoints|. Result vs Fusion: centre (1.44, 18.56, -1.44) vs (1.58, 18.42, -1.58); spoke
  lengths 4.74/3.78 vs 4.63/3.76 mm; curvature along the spokes 0.25 -> 0.03 -> 0 (Fusion
  0.26 -> 0.07, then a jump) and 0.26, peak 0.34 -> 0 (Fusion 0.26, peak 0.31, 0.22, jump).
- Measured: corner/fillet and corner/face seams exact G2/G3 (survive STEP round trip); spokes
  0.002-0.017 deg (box, prism, mixed), curvature across spokes equal on the symmetric box and
  within ~8% near the centre on asymmetric corners. Corner seams are measured with a 0.01 R
  window: the patches build curvature up steeply next to their seams and the default 0.05 R
  window reported a false 43% G3 miss.
- G1 corners use our cubic G1 sections (the exact circle is rational and cannot be continued
  by a polynomial patch).
