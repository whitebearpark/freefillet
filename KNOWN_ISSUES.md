# Known issues

Each issue names the corpus case (in `tests/corpus.py`) that reproduces it, or the case still to add.

| Issue | Behaviour now | Planned |
| --- | --- | --- |
| Setback corner with only some edges at the vertex selected | Refused cleanly (`corner_two_of_three`) | Phase 4: corner type for unselected edges |
| Setback corners on curved faces | Refused cleanly (planar faces at the vertex only) | Trim curves in the face's parameter space, ribbons from the surface |
| Mixed convex/concave corner at G3 (`corner_mixed_concave`) | Valid, export-clean, but spokes 0.07 deg and the corner/face G3 holds only within ~0.01 mm of two trims (curvature builds up too steeply there). G2 is clean | Better parametrisation of the in-plane rows near the trims |
| Mixed convex/concave corner at R3 (same solid) | Refused cleanly: OCCT makes no corner patch (its fillets meet directly) | Own contact solver for corners |
| Setback corner spokes | G1 to < 0.02 deg; curvature across spokes within ~8% near the centre on asymmetric corners (exact elsewhere and on symmetric corners) | Exact G2 at the valence-2n centre is open |
| Chord-length mode with setback corners | Refused cleanly | With the own contact solver |
| Chain joints are G1 only | By design where the filleted faces are only G1 there (`chain_rounded_corner`, `chain_stadium_loop`); a chain over G2-joined faces would allow G2 joints, but they are still built and required at G1 | Raise the joint target to the base faces' own continuity (D-012) |
| Curved end face that the blend runs along (nearly tangent) | Refused cleanly ("runs along its curved end face") | Needs a corpus case |
| End faces with holes | Refused cleanly | Small fix when a corpus case needs it |
| Chord mode on edges whose angle or curvature varies | Refused cleanly if one radius cannot hold the chord within 0.2% (`freeform_both`) | Own contact solver with variable radius |
| Fillet too large for its faces | Clean failure from the OCCT scaffold (`runs_out_of_room`) | Same as OCCT; our own solver may fit more cases later |
| Zebra stripes follow the camera only when re-run | Static per run | Hook a camera sensor to refresh |
| PartDesign Body | The feature is a Part feature (works on a Body's tip shape, sits outside the Body) | PartDesign::FeaturePython wrapper, Phase 5 |
| `make_review.py`: some shaded shots are blank (`box_convex_90`, all three; G1 of `end_on_cylinder`) | Renderer only; same with the pre-Phase-3 script. Zebra and comb shots are fine | Check camera placement for the first shot |
| Phase 4 corner compared with Fusion on one solid (R3 box); prism and mixed corners not yet seen in Fusion | v5 STEP set sent for review | Calibrate further from the user's verdict |
| Phase 3 Fusion comparison by eye only (renders) | Chain and curved-end shapes not yet measured against Fusion section curvature | Measure from the user's Fusion STEP files if a difference is ever seen |
| Only tested on FreeCAD 1.1.3 / OCCT 7.9.3 | 26.3 (OCCT 8) not yet run | Run the suite on 26.3 RC |
