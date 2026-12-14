# Rhino 9 test procedure (you must run this; not yet run by the author)

1. Install: nothing to install. `_ScriptEditor`, File > Open `Series60_Hull_Generator_v3.0.py`, Run. (Needs Rhino 9 Python 3 with RhinoCommon.)
2. Automatic: open `tests/rhino_selftest.py` in the ScriptEditor and Run. It builds 6 configurations (reference, cruiser, bulbous, unsplit, Cb 0.60, Cb 0.80) in headless documents, tests edit-preservation, the overwrite guard, Rebuild and MirrorToPort, and writes `~/S60_rhino_test_report.txt`. Send me that file and the command-history text if anything FAILS.
3. Manual: run the macro with defaults -> expect VALIDATION PASSED, Cb 0.784, volume ~11327.4 m3, 9 faces, 0 naked. Run `PointsOn`, drag a point, `Rebuild`, `Validate`. Run `Export`, import the STEP into a new Rhino file / FreeCAD.
4. Run Rhino `_Check` and `_SelfIntersect`-style checks on S60_Hull_Solid (RhinoCommon has no general API self-intersection test; the macro only checks centreplane crossings).
Not covered by the self-test: Export command sequence, mouse grip dragging.
