# G2 Fillet for FreeCAD

Curvature-continuous fillets (G1, G2, G3) on solid edges, plus the tools to judge them:
curvature combs, zebra (reflection-line) stripes and a seam continuity report.

Status: Phases 0–3 of the project brief, Phase 4 started. Single edges, closed loops and tangent
edge chains (open or closed), between any face types including freeform B-spline faces. Fillets
may end on planar or curved end faces. Phase 4: setback corners where every edge at a vertex is
selected and the faces there are planar (Fusion-style layout, exact G2/G3 to fillets and faces).

## Install (development)
Clone into your FreeCAD `Mod` folder (or symlink it there):

    <FreeCAD user data>/Mod/g2fillet  ->  this repository

Restart FreeCAD and pick the **G2 Fillet** workbench.

## Use
1. Select one or more edges of a solid.
2. **G2/G3 Fillet**. Edit `Continuity` (G1/G2/G3), `Size`, `SizeMode`
   (Equivalent radius | Chord length), `Tension` (0–1) and `Setback` (corners: where each edge
   fillet stops, 0 = 2 x radius) in the property editor.
3. `Status` and `Continuity_Report` show the result. On failure, the base shape is kept and
   `Status` says why.
4. **Curvature comb** on the fillet face (cross-sections) or on edges. **Zebra stripes** on
   the selected object. **Continuity report** for one face (all its seams) or two faces.

## Headless
    freecadcmd tools/run_tests.py          # unit + corpus tests
    freecadcmd tools/corpus_report.py      # table: every corpus case at G1/G2/G3
    xvfb-run -a freecad tools/make_review.py   # review/ images + .FCStd per case

## Layout
- `freecad/g2fillet/core/`: pure geometry (sections, blend surface, fillet), no GUI
- `freecad/g2fillet/analysis/`: continuity report, combs, zebra
- `freecad/g2fillet/features/`: FeaturePython object
- `tests/`: corpus and tests; `spike/`: Phase 0 API spike and report

See `DECISIONS.md` and `KNOWN_ISSUES.md`. License: LGPL-2.1-or-later.
