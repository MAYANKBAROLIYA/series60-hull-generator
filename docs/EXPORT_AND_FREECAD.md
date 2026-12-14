# STEP / IGES export and FreeCAD Ship

**From Rhino**: action `Export` (selects S60_Hull_Solid, runs `_-Export` to EXPORT_DIRECTORY or the folder of the saved .3dm / your home folder; STEP always, IGES if EXPORT_IGES). It refuses if the solid is invalid and reports if no file was created; the `_-Export` command-line option sequence is untested in Rhino 9 -- fallback: show layer S60::Solid, select it, File > Export Selected, STEP.
**Without Rhino**: `python3 tools/export_cad.py out_dir name KEY=VALUE ...` (needs `cadquery-ocp`). `reference/` was made this way.

Frame already matches FreeCAD Ship: X forward, Y transverse (starboard negative), Z up, origin midship at baseline, metres written as mm by OCC / document units by Rhino (use a metre or mm document consistently; set Ship units accordingly).

**Ship setup** (Ship workbench > Create a new ship): Length 107.5 m, Breadth 19.2 m, Draft 7.0 m; then create weights/tanks as you need. 
**Tested (real FreeCAD 26.3 headless + Ship workbench commit 8ddc63c, not the GUI):** STEP imports as 1 valid closed solid, 9 faces; Ship displaced volume 11327.268 m3 (+0.0003 % vs target), LCB +2.434 m, KB 3.6285 m, wetted 3003.5 m2, BMt 4.21 m.
**Caveat:** Ship reported Cb 0.7789 (true 0.784) and a wrong Cm, because FreeCAD's bounding box of the cut NURBS solid is loose and Ship's coefficients use the overall length. Volume, LCB, KB, areas are unaffected. Use displaced volume / (L B T) for Cb. Ship's own Rhino-style compatibility with STEP is not claimed beyond this test.
