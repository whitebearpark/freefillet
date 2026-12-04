# Known issues

Each issue names the corpus case (in `tests/corpus.py`) that reproduces it, or the case still to add.

| Issue | Behaviour now | Planned |
| --- | --- | --- |
| Fillets that meet at a corner (several chains at one vertex) | Refused cleanly: "setback corners arrive in Phase 4" | Phase 4 |
| Chain joints are G1 only | By design where the filleted faces are only G1 there (`chain_rounded_corner`, `chain_stadium_loop`); a chain over G2-joined faces would allow G2 joints, but they are still built and required at G1 | Raise the joint target to the base faces' own continuity (D-012) |
| Curved end face that the blend runs along (nearly tangent) | Refused cleanly ("runs along its curved end face") | Needs a corpus case |
| End faces with holes | Refused cleanly | Small fix when a corpus case needs it |
| Chord mode on edges whose angle or curvature varies | Refused cleanly if one radius cannot hold the chord within 0.2% (`freeform_both`) | Own contact solver with variable radius |
| Fillet too large for its faces | Clean failure from the OCCT scaffold (`runs_out_of_room`) | Same as OCCT; our own solver may fit more cases later |
| Zebra stripes follow the camera only when re-run | Static per run | Hook a camera sensor to refresh |
| PartDesign Body | The feature is a Part feature (works on a Body's tip shape, sits outside the Body) | PartDesign::FeaturePython wrapper, Phase 5 |
| `make_review.py`: some shaded shots are blank (`box_convex_90`, all three; G1 of `end_on_cylinder`) | Renderer only; same with the pre-Phase-3 script. Zebra and comb shots are fine | Check camera placement for the first shot |
| Phase 3 Fusion comparison by eye only (renders) | Chain and curved-end shapes not yet measured against Fusion section curvature | Measure from the user's Fusion STEP files if a difference is ever seen |
| Only tested on FreeCAD 1.1.3 / OCCT 7.9.3 | 26.3 (OCCT 8) not yet run | Run the suite on 26.3 RC |
