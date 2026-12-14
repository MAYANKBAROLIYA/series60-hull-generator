"""Knot/control-point convention check against McNeel's openNURBS (pip install rhino3dm).
The same data layout is what s60hull/rhino_backend.py hands to RhinoCommon."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import rhino3dm
from s60hull import hull, topology, bspline as bs

def run(path=None):
    model = hull.build_model()
    doc = rhino3dm.File3dm()
    doc.Settings.ModelUnitSystem = rhino3dm.UnitSystem.Meters
    worst = 0.0
    for shell in topology.describe(model)["shells"]:
        net, ku, kv = shell["net"], shell["ku"], shell["kv"]
        srf = rhino3dm.NurbsSurface.Create(3, False, 4, 4, len(net), len(net[0]))
        for i, k in enumerate(ku[1:-1]):
            srf.KnotsU[i] = k
        for i, k in enumerate(kv[1:-1]):
            srf.KnotsV[i] = k
        for i, row in enumerate(net):
            for j, p in enumerate(row):
                srf.Points[(i, j)] = rhino3dm.Point4d(p[0], p[1], p[2], 1.0)
        assert srf.IsValid, shell["name"]
        for a in range(23):
            u = ku[0] + (ku[-1] - ku[0]) * a / 22.0
            for b in range(13):
                v = b / 12.0
                q = srf.PointAt(u, v)
                mine = bs.surface_point(ku, kv, net, u, v)
                worst = max(worst, max(abs(q.X - mine[0]), abs(q.Y - mine[1]), abs(q.Z - mine[2])))
        attr = rhino3dm.ObjectAttributes()
        attr.Name = shell["name"]
        doc.Objects.AddSurface(srf, attr)
    if path:
        assert doc.Write(path, 8)
    return worst

if __name__ == "__main__":
    w = run(sys.argv[1] if len(sys.argv) > 1 else None)
    print("openNURBS vs generator, max point difference: %.2e m" % w)
    assert w < 1e-9
