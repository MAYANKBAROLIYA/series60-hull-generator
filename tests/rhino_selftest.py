# -*- coding: utf-8 -*-
#! python 3
"""Rhino 9 self-test / diagnostic. Run with _ScriptEditor (Python 3), or _-RunPythonScript.

Builds every case in a throw-away headless document, so your open model is not touched.
The report is printed and written to S60_rhino_test_report.txt in your home folder.
Keep this file inside the package folder 'tests' (it imports ../s60hull)."""
import os
import sys
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
for name in [m for m in sys.modules if m.startswith("s60hull")]:
    del sys.modules[name]

import Rhino
import Rhino.Geometry as rg

from s60hull import rhino_backend as rb
from s60hull import series60

LINES = []


def say(text):
    LINES.append(text)
    Rhino.RhinoApp.WriteLine(text)


def natural(cb, lpp=107.5):
    e, p, r = series60.natural_lengths(cb, lpp)
    return {"CB": cb, "BOW_LENGTH": e, "PARALLEL_BODY_LENGTH": p, "AFT_LENGTH": lpp - e - p}


CASES = [
    ("reference", {}),
    ("reference, cruiser stern", {"STERN_TYPE": "cruiser"}),
    ("reference, bulbous bow", {"BOW_TYPE": "bulbous"}),
    ("reference, unsplit shell", {"SPLIT_SHELL_AT_SHOULDERS": False}),
    ("Cb 0.60 natural lengths", natural(0.60)),
    ("Cb 0.80 natural lengths", natural(0.80)),
]


def new_context():
    doc = Rhino.RhinoDoc.CreateHeadless(None)
    doc.ModelUnitSystem = Rhino.UnitSystem.Meters
    doc.ModelAbsoluteTolerance = 0.001
    return rb.Context(doc)


def expect(condition, label, failures):
    say("    [%s] %s" % ("PASS" if condition else "FAIL", label))
    if not condition:
        failures.append(label)


def move_control_point(ctx, failures):
    """Edit one interior control point of the aft starboard surface."""
    obj = sorted([o for o in ctx.objects("shell") if o.Attributes.Name.endswith("Starboard")],
                 key=lambda o: o.Attributes.Name)[0]
    srf = rb.surface_of(obj)
    i, j = srf.Points.CountU // 2, srf.Points.CountV // 2
    p = srf.Points.GetControlPoint(i, j).Location
    srf.Points.SetPoint(i, j, rg.Point3d(p.X, p.Y - 0.15, p.Z))
    expect(ctx.doc.Objects.Replace(obj.Id, srf), "replace edited surface", failures)


def run_case(label, config, failures, test_editing):
    say("CASE: %s" % label)
    ctx = new_context()
    model = rb.generate(config, ctx)
    report = rb.validate(ctx)
    cfg = model.cfg
    expect(report["ok"], "one valid, closed, manifold, outward solid", failures)
    expect(abs(report["cb"] - cfg["CB"]) <= cfg["SOLID_CB_TOLERANCE"],
           "Cb measured on the Rhino solid %.5f (requested %.5f)" % (report["cb"], cfg["CB"]), failures)
    expect(abs(report["volume_m3"] - model.hydro["volume"]) < 0.5,
           "Rhino volume %.3f agrees with generator %.3f" % (report["volume_m3"], model.hydro["volume"]), failures)
    expect(abs(report["breadth_m"] - cfg["B"]) < 0.002, "breadth %.4f" % report["breadth_m"], failures)
    expect(abs(report["depth_m"] - cfg["D"]) < 0.002, "depth %.4f" % report["depth_m"], failures)
    expect(report["symmetry_error_m"] < 1e-4, "symmetry error %.2e m" % report["symmetry_error_m"], failures)
    expect(report["centreplane_crossings"] == 0, "no centreplane crossings", failures)
    if not test_editing:
        return
    say("  editing and rebuild")
    move_control_point(ctx, failures)
    expect(len(rb.edited_surfaces(ctx)) == 1, "edit detected", failures)
    try:
        rb.generate(config, ctx)
        refused = False
    except rb.BuildError:
        refused = True
    expect(refused and len(rb.edited_surfaces(ctx)) == 1, "Generate refuses to discard the edit", failures)
    rb.rebuild(ctx)
    after = rb.validate(ctx)
    expect(after["ok"], "solid rebuilt from edited surface is closed and valid", failures)
    expect(after["volume_m3"] > report["volume_m3"] + 0.05, "edit is present in the rebuilt solid", failures)
    expect(after["symmetry_error_m"] > 0.01, "one-sided edit is reported as asymmetry", failures)
    rb.mirror_to_port(ctx)
    rb.rebuild(ctx)
    mirrored = rb.validate(ctx)
    expect(mirrored["ok"] and mirrored["symmetry_error_m"] < 1e-4, "MirrorToPort restores symmetry", failures)
    rb.control_points(True, ctx)
    rb.control_points(False, ctx)


def main():
    failures = []
    say("Series 60 generator self-test | Rhino %s | Python %s" % (Rhino.RhinoApp.Version, sys.version.split()[0]))
    for n, (label, config) in enumerate(CASES):
        try:
            run_case(label, config, failures, test_editing=(n == 0))
        except Exception:
            failures.append(label + " raised")
            say(traceback.format_exc())
    say("RESULT: %s" % ("ALL PASSED" if not failures else "%d FAILURE(S): %s" % (len(failures), "; ".join(failures))))
    say("Not covered here (needs the active document): STEP/IGES export, grip dragging with the mouse.")
    path = os.path.join(os.path.expanduser("~"), "S60_rhino_test_report.txt")
    with open(path, "w") as handle:
        handle.write("\n".join(LINES))
    say("Report written to " + path)
    return failures


if __name__ == "__main__":
    main()
