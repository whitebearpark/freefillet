# Fusion 360 reference corners (Phase 4 calibration)

Made by the user in Fusion 360 (2026-12-04): stock Fillet, Curvature (G2) continuity, default
weight, R3 on all three edges at one box corner, one fillet feature. Exported as STEP.

| File | Corner type |
| --- | --- |
| `corner_R3_G2_setback.step` | Setback (default setback distances), the Phase 4 target |
| `corner_R3_G2_rolling_ball.step` | Rolling ball (reference) |

Box: 30 x 20 x 40 mm, exported Y-up, so it lies at x 0..30, y 0..20, z -40..0. The
filleted corner is at (0, 20, 0); its edges run along +x (30 mm), -y (20 mm) and -z (40 mm).

Measured on import (FreeCAD 1.1.3):
- **Setback**: 15 faces. Each edge fillet stops **6.0 mm (= 2R)** from the corner and becomes
  five-sided (its end edge borders two corner patches). The corner is **6 four-sided bicubic
  patches** (7 x 8 poles, area 9.86 mm^2 each) with three-fold symmetry, filling the region
  out to 6 mm along each edge.
- **Rolling ball**: 10 faces. One four-sided bicubic patch (11 x 11 poles, one side degenerate
  to a point) ends exactly at the 3 mm contact lines; the edge fillets stay four-sided.
- Edge fillet sections: cubic B-splines, 8-10 poles (as in D-010).
- Fusion's tolerances in these files reach ~0.006 mm (above our 1e-3 mm export limit).
