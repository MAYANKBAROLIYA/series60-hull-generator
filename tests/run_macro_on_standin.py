"""Runs the standalone macro's Generate/Validate/Rebuild actions against the stand-in."""
import os, runpy, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import fake_rhino
fake_rhino.install(verbose=True)
macro = runpy.run_path(os.path.join(HERE, "..", "Series60_Hull_Generator_v3.0.py"), run_name="macro")
root = macro["_load"]()
for action in ("Generate", "Validate", "PointsOn", "PointsOff", "Rebuild", "Export", "nonsense"):
    root.rhino_backend.run(action, macro["USER_CONFIG"])
root.rhino_backend.run("Generate", dict(macro["USER_CONFIG"], AFT_LENGTH=44.0))
root.rhino_backend.run("Generate", dict(macro["USER_CONFIG"], BOW_LENGTH=20.0, PARALLEL_BODY_LENGTH=60.0, AFT_LENGTH=27.5))
