# Known limitations
- **Not executed in Rhino 9.** API usage was checked against RhinoCommon 7.7 stubs (all members present except two guarded ones: `NurbsSurfaceKnotList` indexer and `Brep.IsValidWithLog`), plus a stand-in and rhino3dm (openNURBS) comparison -- these are not Rhino results.
- Offsets transcription is not certified against the original report; fit to published offsets: rms 13-27 mm (0.16-0.33 % of B/2) to 1.0T, max up to 139 mm (Cb 0.80), up to 174 mm near deck at the stem (fairing trade-off, FAIRING_WEIGHT).
- Series 60 has no topsides above 1.5T, bow shapes, bulb or cruiser stern: those are generic reconstructions (bulb non-Series-60). Series 60 validity: L/B ~5.5-8.5, B/T 2.5-3.5 (from memory; the reference L/B 5.6 is near the lower limit).
- No propeller aperture, rudder, sheer, camber. Keel/sternpost minimum half-siding 0.10 m.
- Stem is deliberately sharp (G0 across centreplane); cruiser counter is G1.
- Editing control points near split seams can open gaps (reported); use SPLIT_SHELL_AT_SHOULDERS=False for heavy editing.
- FreeCAD Ship Cb/Cm report wrongly for NURBS solids (see EXPORT doc); FreeCAD GUI untested.
- Natural lengths of the 0.65 / 0.70 parents follow report Table 2 (as fetched); they differ from v2.6.4's.

# Change log v2.6.4 -> v3.0 (audit findings)
- FIXED: STERN_TYPE 'transom'/'cruiser' was silently overwritten with 'flat'. Both now real.
- FIXED: flare applied amidships made breadth 19.462 m on a 19.2 m ship; breadth now exactly B.
- FIXED: Cb was computed from the offset model and corrected by scaling end half-breadths; now measured on the NURBS surface and met by a station shift that keeps sections and lengths.
- FIXED: arbitrary Bezier deck guide + Sweep2 bow; now a single faired surface ending on a pointed stem line.
- FIXED: model name typo 8214W-B4 -> 4214W-B4; 49 self-tests passed despite the above -- replaced by geometry-level tests.
- NEW: edit-safe Rebuild, overwrite guard, MirrorToPort, control-point toggles, seam/naked-edge diagnostics, independent solid hydrostatics, incompatibility report, STEP/IGES export, FreeCAD check.
- Architecture: modular package + generated single-file macro.
