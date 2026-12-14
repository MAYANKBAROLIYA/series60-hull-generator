"""Write STEP / IGES without Rhino (needs: pip install cadquery-ocp).

usage: python export_cad.py [output_dir] [name] [KEY=VALUE ...]
"""
import os, sys, ast
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from s60hull import hull, occ_backend as occ

def main(argv):
    out = argv[0] if argv else "."
    name = argv[1] if len(argv) > 1 else "S60_hull"
    cfg = {}
    for item in argv[2:]:
        key, value = item.split("=", 1)
        try:
            cfg[key] = ast.literal_eval(value)
        except (ValueError, SyntaxError):
            cfg[key] = value
    model = hull.build_model(cfg, log=print)
    solid, _ = occ.build_solid(model)
    report = occ.check_solid(solid)
    print(report)
    if not report["ok"]:
        raise SystemExit("Solid failed validation; nothing exported")
    os.makedirs(out, exist_ok=True)
    occ.write_step(solid, os.path.join(out, name + ".step"))
    occ.write_iges(solid, os.path.join(out, name + ".igs"))
    print("wrote", os.path.join(out, name + ".step / .igs"))

if __name__ == "__main__":
    main(sys.argv[1:])
