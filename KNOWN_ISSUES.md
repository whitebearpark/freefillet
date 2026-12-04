# Known issues

Each issue names the corpus case (in `tests/corpus.py`) that reproduces it, or the case still to add.

| Issue | Behaviour now | Planned |
| --- | --- | --- |
| Fillets that meet other fillets (edge chains, corners) | Refused cleanly: "arrive in Phases 3-4" | Phase 3 (chains), Phase 4 (setback corners) |
| Open fillet ending on a curved (non-planar) end face | Refused cleanly | Needs blend/end-face intersection; Phase 3 |
| End faces with holes | Refused cleanly | Small fix when a corpus case needs it |
| Chord mode on edges whose angle or curvature varies | Refused cleanly if one radius cannot hold the chord within 0.2% (`freeform_both`) | Own contact solver with variable radius |
| Fillet too large for its faces | Clean failure from the OCCT scaffold (`runs_out_of_room`) | Same as OCCT; our own solver may fit more cases later |
| Zebra stripes follow the camera only when re-run | Static per run | Hook a camera sensor to refresh |
| PartDesign Body | The feature is a Part feature (works on a Body's tip shape, sits outside the Body) | PartDesign::FeaturePython wrapper, Phase 5 |
| Only tested on FreeCAD 1.1.3 / OCCT 7.9.3 | 26.3 (OCCT 8) not yet run | Run the suite on 26.3 RC |
