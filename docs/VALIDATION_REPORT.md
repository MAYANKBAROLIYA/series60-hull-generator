# Validation and benchmark report

## A. Executed here (no Rhino)
| Test | Result |
|---|---|
| tests/test_numerics.py (22: compile, macro == package, config validation, PCHIP, parent reproduces published offsets, station shift, B limit, exact knot split, seam G1, prismatic PMB, bow/transom/cruiser boundaries, port mirror, no folds, fairness, Gauss vs Simpson volume, reference regression, resolution independence, determinism, incompatibility report) | 22/22 pass |
| tests/test_geometry_occ.py: 18 configs (reference; cruiser; bulbous; both; Cb 0.60-0.80 at natural lengths; flare 0/15; no rake; unsplit; D=12, 7.3; LCB target 2.0) built to a sewn OpenCASCADE solid | all valid, closed, manifold, no naked edges, no self-interference, positive volume; Cb within 1e-3 of request (bulb cases 0.78407), OCC underwater volume equals NURBS integral within 0.0003 m3 |
| STEP and IGES round trip (OCC) | valid |
| openNURBS (rhino3dm) surface vs generator | max diff 2.1e-14 m |
| Real FreeCAD 26.3 headless + Ship workbench | see EXPORT_AND_FREECAD.md |
| API check against RhinoCommon 7.7 stubs | all used members present except 2 guarded |
| rhino_selftest.py on a stand-in for Rhino (tests/fake_rhino.py) | ALL PASSED -- exercises backend logic only, NOT a Rhino result |
| Standalone macro driven on the stand-in: Generate, Validate, points, Rebuild, error paths (bad length sum, incompatibility, unknown action) | behaves as intended; Export correctly reports no file on stand-in |

## B. Reference case (section 3), from the NURBS surface
LPP 107.5, B 19.200, D 9.500, T 7.0, LOA 108.5. Volume below T **11327.365 m3** vs target 11327.232 (**+0.133 m3, +0.0012 %**); Cb 0.78401; raw parent Cb 0.7859, station shift -0.0162; LCB +2.434 m (+2.264 % L); KB 3.629 m; Awp 1770.8 m2; Cm 0.9925; BMt 4.21 m; total hull volume 15876.5 m3; 9 faces; symmetry error 0. Independent OCC solid and FreeCAD volumes agree (11327.37 / 11327.27 m3).

## C. Fidelity to published parents (400 ft proportions, all 25x8 points)
| Parent Cb | rms to 1.0T | max to 1.0T | rms to 1.5T | max to 1.5T |
|---|---|---|---|---|
| 0.60 | 13 mm | 70 | 23 | 174 |
| 0.65 | 13 | 67 | 18 | 118 |
| 0.70 | 15 | 96 | 18 | 107 |
| 0.75 | 18 | 93 | 20 | 123 |
| 0.80 | 27 | 139 | 29 | 149 |
Fairness: waterline curvature reversals <= 2, section reversals <= 2, min interior half-breadth 0.019 m, no fold (dx/du >= 0.92).

## D. NOT executed -- requires your Rhino 9
Everything in rhino_backend.py against the real RhinoCommon: surface creation, JoinBreps / CreatePlanarBreps behaviour and tolerances, Boolean hydrostatics, `_-Export`, grip display, selftest. Follow docs/RHINO_TEST_PROCEDURE.md. No Rhino result is claimed. Also not executed: FreeCAD GUI import, an independent human review (the code was self-reviewed only).
