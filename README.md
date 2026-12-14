# series60-hull-generator
Python-based parametric generation of Series 60 ship hull geometry in Rhino, with principal-dimension control, surface development and sectional-area integration for displacement and block coefficient verification.

# Series 60 Parametric Hull Generator v3.0

Rhino 9 (CPython 3 / RhinoCommon) macro + pure-Python geometry package. Replaces v2.6.4.

**Rhino 9 itself was not available while this was written. Nothing here has been run inside Rhino.**
See docs/VALIDATION_REPORT.md for exactly what was executed and what you must run.

## Contents
- `Series60_Hull_Generator_v3.0.py` standalone macro (all package sources embedded; this is all Rhino needs)
- `s60hull/` the same code as a package (`rhino_backend.py` is the only Rhino-dependent file; `occ_backend.py` is an OpenCASCADE test/export backend)
- `tests/rhino_selftest.py` **run this in Rhino 9** (see docs/RHINO_TEST_PROCEDURE.md)
- `tests/test_numerics.py`, `test_geometry_occ.py`, `test_opennurbs.py` executed here (no Rhino)
- `tools/export_cad.py` STEP/IGES without Rhino; `tools/fidelity.py`; `tools/plot_lines.py`
- `freecad/s60_freecad_ship_check.py` FreeCAD + Ship workbench check
- `reference/` STEP, IGES, shells-only .3dm and lines plan of the section-3 reference case
- `docs/` configuration, architecture, validation, installation, export, limitations, change log

## Quick start (Rhino 9)
1. `_ScriptEditor`, open `Series60_Hull_Generator_v3.0.py` (Python 3).
2. Edit `USER_CONFIG` (defaults = the section-3 reference ship). Run.
3. Choose an action at the command line: `Generate`, `Rebuild`, `Validate`, `PointsOn`, `PointsOff`, `MirrorToPort`, `Export`. Set `ACTION = "Generate"` to skip the prompt.
4. Read the `[S60]` messages in the command history. Validation prints PASSED or FAILED.

Document units may be anything; inputs are always metres. Frame: origin midship on the baseline, X forward, Y port positive (starboard negative), Z up.
