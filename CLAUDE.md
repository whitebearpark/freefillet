# FreeFillet (internal package name: g2fillet)

FreeCAD add-on: G1/G2/G3 fillets on solid edges, plus curvature combs, zebra stripes and a
seam continuity report. Read `DECISIONS.md` (why things are the way they are, D-001..D-016)
and `KNOWN_ISSUES.md` before changing the algorithm.

## Setup (cloud container has no FreeCAD)
Install FreeCAD 1.1 from conda-forge with micromamba into a scratch prefix (not the repo):

    micromamba create -y -p <prefix> -c conda-forge "freecad>=1.1,<1.2"

Then `<prefix>/bin/freecadcmd` is the headless interpreter (FreeCAD 1.1.x, OCCT 7.9, Python 3.14).
The GUI renderer needs `xvfb-run -a <prefix>/bin/freecad tools/make_review.py`.

## Commands (run from the repo root)
- Tests: `freecadcmd tools/run_tests.py` (all must pass; ~4.5 min). Filter with
  `G2F_TEST_PATTERN=test_continuity.py`.
- Corpus table: `freecadcmd tools/corpus_report.py`.
- STEP demos for the user to compare in Fusion: `freecadcmd tools/export_step.py`
  (writes `review/step/<case>_<version>.step`; set `G2F_EXPORT_VERSION`, default in the
  script; bump the version for every set sent to the user; one radius for all cases,
  `G2F_EXPORT_RADIUS`, default 3 mm; `G2F_CASES=a,b` for a subset). `review/` is git-ignored.

## Layout
- `freecad/g2fillet/core/`: geometry, no GUI. `fillet.py` (OCCT scaffold + surface swap +
  assembly), `blend.py` (section poles, fair middle poles, blend surface), `section.py`,
  `corner.py` (setback corner patches, pure geometry), `setback.py` (corner groups in a solid).
- `freecad/g2fillet/analysis/`: continuity report, combs, zebra, `integrity.py`
  (export-cleanliness check every result must pass).
- `freecad/g2fillet/features/`: the FeaturePython object. `init_gui.py`: workbench.
- `tests/corpus.py`: the test solids (CASES). Add a case for every new bug or feature.
- `tests/reference/fusion/`: the user's Fusion G2 corner STEP files (setback, rolling ball) for
  calibrating Phase 4; measurements in its README.

## Rules learned the hard way
- A result must pass `analysis.integrity.export_problems` (tolerances <= 1e-3 mm, 2D/3D edge
  curves agree). FreeCAD's `isValid()` is not enough: Fusion honours tolerances and showed
  warped fillets from a 4-8 mm vertex tolerance that FreeCAD accepted (D-009).
- Never use `ShapeFix_Edge.fixVertexTolerance` on blend cap edges; vertex tolerances come from
  measured gaps (`_raise_vertex_tolerances`). Vertices swapped in from the scaffold must take
  the orientation of the vertex they replace.
- Section shape is calibrated against Fusion 360's stock G2 fillet (D-010, D-011). Re-measure
  against the user's Fusion STEP files before changing `CHORD_SPREAD_G2`,
  `g3_corner_spread` or the fairness order. The user reviews by eye in Fusion renders and
  with curvature combs; numbers from section-curvature profiles back up or rule out what
  they see.
- Never run `ShapeFix_Wire.fixShifted` on a face that shares its surface and edges with
  another face (it shifts their pcurves too). Faces with a seam are patched, not rebuilt.
- FreeCAD quirks: no `Face.isSeam` (a seam is listed twice in `Wire.OrderedEdges`); `freecad` is a namespace package (append the repo's `freecad/` to
  `freecad.__path__`); flush stdout before `os._exit`; surfaces have `getDN` (no getD1);
  `distToShape` to a solid is 0 inside it (use a compound of its faces); `Part.__sortEdges__`
  copies edges; read `Vector2d` as `.x/.y`, not by unpacking.

- Seams next to corner patches need a 0.01 R measuring window (`seam_report(h=...)`); the
  default 0.05 R reports false G3 misses there (D-016).
- `tests/corpus.KNOWN_WEAK` lists (case, level) pairs exempt from the continuity asserts;
  each must have a KNOWN_ISSUES entry.

## Status
Phases 0-3 done and accepted after Fusion review (single edges, closed loops, tangent chains, fillets ending on curved faces;
any face types). Chain joints and corner spokes are required at G1 only (`required_level`).
Phase 4 in progress (D-016): setback corners with all edges at the vertex selected, planar faces;
v5 STEP set (corner_box, corner_prism at R3, corner_mixed_concave at R2) awaiting Fusion review.
Commit messages: no model names. Push to `main` only when the user asks.
